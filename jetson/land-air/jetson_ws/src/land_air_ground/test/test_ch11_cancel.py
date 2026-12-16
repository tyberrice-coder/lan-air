"""No hardware. Exercise Linux abstract sockets between independent CLI sessions."""
import os
import select
import socket
import sys
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import patch

from land_air_ground import ch11_cancel as cancel


@unittest.skipUnless(sys.platform.startswith('linux'), 'Linux local USB coordination')
class TestCancelGuard(unittest.TestCase):
    def device(self):
        master, slave = os.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        return os.ttyname(slave)

    def test_cancel_waits_until_close(self):
        dev = self.device()
        events = []

        def stop(alias):
            with cancel.CancelGuard('stop', alias) as guard:
                guard.check()
                events.append('second open')

        with tempfile.TemporaryDirectory() as directory, ThreadPoolExecutor(1) as pool:
            alias = os.path.join(directory, 'alias')
            os.symlink(dev, alias)
            with cancel.CancelGuard('forward', dev) as guard:
                guard.check_port(alias)
                guard.check()
                with self.assertRaises(RuntimeError):
                    with cancel.CancelGuard('left-track', alias):
                        self.fail('two owners')
                result = pool.submit(stop, alias)
                self.assertTrue(select.select([guard], [], [], 1.)[0])
                with self.assertRaisesRegex(RuntimeError, 'stop'):
                    guard.check()
                self.assertFalse(result.done())
                events.extend(('owner STOP', 'owner close'))
            result.result(timeout=2)
            self.assertEqual(events, ['owner STOP', 'owner close', 'second open'])
            with cancel.CancelGuard('fold', dev) as next_owner:
                next_owner.check()

    def test_pending_confirmation_not_reactivated(self):
        dev = self.device()
        with cancel.CancelGuard('fold', dev) as guard:
            with patch.object(cancel, '_TIMEOUT', .08), self.assertRaisesRegex(RuntimeError, 'Ctrl.C'):
                with cancel.CancelGuard('stop', dev):
                    self.fail('must not open a busy device')
            for _ in range(2):
                with self.assertRaisesRegex(RuntimeError, 'stop'):
                    guard.check()

    def test_device_identity(self):
        dev = self.device()
        other = self.device()
        with cancel.CancelGuard('left-track', dev) as guard:
            with cancel.CancelGuard('stop', other):
                guard.check()
                with self.assertRaises(RuntimeError):
                    guard.check_port(other)
        with self.assertRaises(ValueError):
            cancel.CancelGuard('stop', __file__)

    def test_filter_messages_and_credentials(self):
        with cancel.CancelGuard('forward', self.device()) as guard:
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sender:
                sender.sendto(b'invalid', guard._addr)
                sender.sendto(cancel._STOP + b' extra', guard._addr)
                guard.check()
                with patch.object(guard, '_uid', os.getuid() + 1):
                    sender.sendto(cancel._STOP, guard._addr)
                    guard.check()
                sender.sendto(cancel._STOP, guard._addr)
                with self.assertRaisesRegex(RuntimeError, 'stop'):
                    guard.check()

    def test_clean_on_exception_and_stop_priority(self):
        dev = self.device()
        with self.assertRaises(KeyboardInterrupt):
            with cancel.CancelGuard('fold', dev):
                raise KeyboardInterrupt
        with cancel.CancelGuard('stop', dev):
            with self.assertRaises(RuntimeError):
                with cancel.CancelGuard('stop', dev):
                    self.fail('two stop owners')
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as reservation:
            reservation.bind(cancel.CancelGuard('stop', dev)._priority)
            with self.assertRaises(RuntimeError):
                with cancel.CancelGuard('forward', dev):
                    self.fail('cannot race a stop during handover')
        with cancel.CancelGuard('board', dev) as guard:
            guard.check()


if __name__ == '__main__':
    unittest.main()
