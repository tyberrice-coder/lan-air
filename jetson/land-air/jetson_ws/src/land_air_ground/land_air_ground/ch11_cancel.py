"""Local cancellation for the Linux CH11 CLI. Only the serial owner sends USB data."""
import errno
import os
import socket
import stat
import struct
import time
from contextlib import ExitStack


_CREDENTIALS = struct.Struct('3i')  # Linux ucred: pid, uid, gid
_STOP = b'CJ11 STOP'
_TIMEOUT = 1.85


def _identity(device):
    info = os.stat(device)
    if not stat.S_ISCHR(info.st_mode):
        raise ValueError('CH11 需要串口字符设备')
    return info.st_rdev


class CancelGuard:
    """Wrap open through close. Poll check() before claiming and during motion.

    Never check for cancellation inside the owner's STOP or its cleanup queries.
    A stop guard acquires the port only after its previous owner has closed it.
    """
    def __init__(self, name, device=None):
        if device is None:
            from serial.tools.list_ports import comports
            from .usb_mavlink import find_port
            device = find_port(os.environ.get('LAND_USB_DEV'), comports())
        self.device = device
        self._dev = _identity(device)
        self._uid = os.getuid()
        self._addr = f'\0land-air.ch11.{self._uid}.{self._dev}'
        self._priority = self._addr + '.stop'
        self._stopping = name == 'stop'
        self._cancelled = False
        self._stack = ExitStack()

    def _socket(self):
        sock = self._stack.enter_context(socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM))
        sock.setblocking(False)
        return sock

    def __enter__(self):
        try:
            self._owner = self._socket()
            self._owner.setsockopt(socket.SOL_SOCKET, socket.SO_PASSCRED, 1)
            lock = self._socket()
            if self._stopping:
                # Reserve the handover gap so another action cannot get ahead.
                lock.bind(self._priority)
                self._take_over(lock)
            else:
                self._owner.bind(self._addr)
                try:
                    lock.connect(self._priority)
                except ConnectionRefusedError:
                    pass
                else:
                    raise RuntimeError('正在撤销 Jetson 控制，不能启动新的操作')
            return self
        except BaseException as exc:
            self._stack.close()
            if isinstance(exc, OSError) and exc.errno == errno.EADDRINUSE:
                raise RuntimeError('此设备已有 CH11 会话，请先等它结束或使用 stop') from exc
            raise

    def _take_over(self, notifier):
        end = time.monotonic() + _TIMEOUT
        sent = False
        while time.monotonic() < end:
            try:
                self._owner.bind(self._addr)
                return
            except OSError as exc:
                if exc.errno != errno.EADDRINUSE:
                    raise
            if not sent:
                try:
                    notifier.sendto(_STOP, self._addr)
                    sent = True
                except (BlockingIOError, ConnectionRefusedError):
                    pass  # Receiver busy or already closing, try acquiring again.
            time.sleep(.01)
        raise RuntimeError('尚未确认原会话释放 USB。若原终端在等待输入，请按 Ctrl+C，再查 board')

    def check_port(self, device):
        if _identity(device) != self._dev:
            raise RuntimeError('USB 设备已更换，取消本次操作')

    def fileno(self):
        return self._owner.fileno()

    def check(self):
        if self._stopping:
            return
        # A datagram remains pending even if the sender times out during input().
        for _ in range(16):
            if self._cancelled:
                break
            try:
                data, controls, flags, _ = self._owner.recvmsg(
                    len(_STOP), socket.CMSG_SPACE(_CREDENTIALS.size))
            except BlockingIOError:
                return
            if data != _STOP or flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
                continue
            for level, kind, buf in controls:
                if (level == socket.SOL_SOCKET and kind == socket.SCM_CREDENTIALS
                        and len(buf) == _CREDENTIALS.size and _CREDENTIALS.unpack(buf)[1] == self._uid):
                    self._cancelled = True
        if self._cancelled:
            raise RuntimeError('已收到本机 stop 请求，取消本次 Jetson 操作')

    def __exit__(self, *exc):
        self._stack.close()
