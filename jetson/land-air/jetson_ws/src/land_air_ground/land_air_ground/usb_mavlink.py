"""Ground-only USB CDC transport. No arming, mode change or RC emulation."""
import argparse
import os
import struct
import sys
import time
from time import sleep
from types import SimpleNamespace

from .bridge import LinkGate

# MAVLink 2 common.TUNNEL, local experimental payloads. No custom XML.
COMMAND, REPORT = 0xCA71, 0xCA72
HOST_SYS, HOST_COMP = 42, 191
REQUEST = struct.Struct('<4sQQQIhhB')
RESPONSE = struct.Struct('<4sQQQIB')
MAGIC = b'LAG1'
FOLD_COMMAND, FOLD_REPORT, FOLD_MAGIC = 0xCA77, 0xCA78, b'LAV2'


def find_port(explicit, ports):
    if explicit:
        if not explicit.startswith('/dev/'):
            raise ValueError('LAND_USB_DEV must be a local /dev/ path')
        return explicit
    found = [p.device for p in ports if (p.vid, p.pid) == (0x3162, 0x0050)]
    if len(found) != 1:
        raise ValueError(f'检测到 {len(found)} 个匹配的 Kakute H7 USB 设备，需要恰好 1 个。'
                         '请运行 ls -l /dev/serial/by-id/，核对后再指定 LAND_USB_DEV。')
    return found[0]


def decode(msg, sysid, kind=REPORT, signature=MAGIC):
    if (msg.get_type() != 'TUNNEL' or msg.get_srcSystem() != sysid or msg.get_srcComponent() != 1
            or msg.target_system != HOST_SYS or msg.target_component != HOST_COMP
            or msg.payload_type != kind or msg.payload_length != RESPONSE.size):
        return None
    magic, stamp, epoch, session, seq, flags = RESPONSE.unpack_from(bytes(msg.payload))
    if magic != signature or flags & 128 or not stamp or not epoch:
        return None
    return SimpleNamespace(timestamp=stamp, mode_epoch=epoch, ack_session_id=session,
                           ack_sequence=seq, ground_mode=bool(flags & 1), rc_valid=bool(flags & 2),
                           auto_permitted=bool(flags & 4), manual_override=bool(flags & 8),
                           propulsion_inhibited=bool(flags & 16), fault_flags=flags & 32,
                           tracks_active=bool(flags & 64), flags=flags)


class UsbBridge:
    magic, command_type = MAGIC, COMMAND

    @classmethod
    def open(cls):
        from serial import Serial
        from serial.tools.list_ports import comports
        port = find_port(os.environ.get('LAND_USB_DEV'), comports())
        sysid = int(os.environ.get('LAND_SYSID', '1'))
        if not 1 <= sysid <= 255 or sysid == HOST_SYS:
            raise ValueError('Check LAND_SYSID, companion uses 42')
        # CDC ACM on this PX4 build ignores the physical baud setting.
        channel = Serial(port, baudrate=115200, timeout=0, write_timeout=.015, exclusive=True)
        try:
            channel.reset_input_buffer()
            return cls(channel, sysid)
        except BaseException:
            channel.close()
            raise

    def __init__(self, channel, sysid=1, clock=time.monotonic):
        from pymavlink.dialects.v20 import common as protocol
        self.proto = protocol
        self.port, self.sysid, self.clock = channel, sysid, clock
        self.mav = protocol.MAVLink(self, srcSystem=HOST_SYS, srcComponent=HOST_COMP)
        self.mav.robust_parsing = True
        self.gate = LinkGate(clock)
        self.next_heartbeat = 0.
        self.heartbeat_at = -float('inf')
        self.seen_sysid = None
        self.version2 = False
        self.report = None
        self.error = ''
        self.closed = False

    def write(self, data):
        if self.port.write(data) != len(data):
            raise OSError('short USB write')
        return len(data)

    def _receive(self, msg):
        if msg.get_type() == 'HEARTBEAT' and msg.autopilot == self.proto.MAV_AUTOPILOT_PX4:
            self.seen_sysid = msg.get_srcSystem()
            if self.seen_sysid == self.sysid and msg.get_srcComponent() == 1:
                self.heartbeat_at = self.clock()
                self.version2 = msg.get_msgbuf()[0] == 0xFD
            return
        status = decode(msg, self.sysid)
        if status is not None and self.version2:
            if self.report and status.timestamp == self.report.timestamp:
                return  # same PX4 sample, no refresh
            if self.report and status.timestamp < self.report.timestamp:
                self.error = 'PX4 clock reset. Restart ground node and verify vehicle.'
                return
            self.report = status
            self.gate.observe(status, None)

    def poll(self):
        if self.error or self.closed:
            return
        try:
            if self.port.closed:
                raise OSError('port closed')
            if self.clock() >= self.next_heartbeat:
                self.mav.heartbeat_send(self.proto.MAV_TYPE_ONBOARD_CONTROLLER,
                                        self.proto.MAV_AUTOPILOT_INVALID, 0, 0,
                                        self.proto.MAV_STATE_ACTIVE)
                self.next_heartbeat = self.clock() + 1.
            size = self.port.in_waiting
            if size > 65536:
                raise OSError('USB receive backlog')
            if size:
                for msg in self.mav.parse_buffer(self.port.read(size)) or ():
                    self._receive(msg)
        except (OSError, ValueError, self.proto.MAVError, struct.error) as exc:
            self.error = f'USB disconnected or invalid data: {exc}'

    @property
    def reason(self):
        if self.error:
            return self.error
        if self.clock() - self.heartbeat_at > 2.5:
            return 'missing PX4 heartbeat'
        if not self.version2:
            return 'MAVLink 2 required'
        if self.report is None:
            return 'waiting for CH11 USB ground extension'
        return self.gate.reason

    def ready(self):
        self.poll()
        return not self.reason

    def reset(self):
        self.poll()
        self.gate.reset()

    def send(self, left, right, enable):
        self.poll()
        if self.closed or self.error or not self.version2:
            return
        self._issue_command(left, right, enable and not self.reason)

    def _issue_command(self, left, right, enable):
        l, r, active = self.gate.command(left, right, enable)
        if self.gate.sequence > 0xffffffff:
            self.error = 'USB sequence exhausted. Restart.'
            return
        challenge = self.report.timestamp if self.report else 0
        payload = REQUEST.pack(self.magic, self.gate.session_id, self.gate.epoch, challenge,
                               self.gate.sequence, round(l * 1000), round(r * 1000), int(active))
        self._transmit(payload)

    def _transmit(self, payload):
        try:
            self.mav.tunnel_send(self.sysid, 1, self.command_type, len(payload), payload.ljust(128, b'\0'))
        except (OSError, ValueError, self.proto.MAVError, struct.error) as exc:
            self.error = f'USB send failed: {exc}'

    def close(self):
        if not self.closed:
            try:
                self.send(0., 0., False)
            finally:
                self.closed = True
                self.port.close()


class FoldDriveBridge(UsbBridge):
    """One terminal approval and one route per calibrated LAV2 session."""

    magic, command_type = FOLD_MAGIC, FOLD_COMMAND
    query = REQUEST.pack(FOLD_MAGIC, 0, 0, 0, 0, 0, 0, 0)

    def __init__(self, channel, sysid=1, clock=time.monotonic):
        super().__init__(channel, sysid, clock)
        self.phase = 'new'
        self.epoch = 0
        self.command_at = self.next_query = 0.

    def _transmit(self, payload):
        if payload != self.query:
            self.command_at = self.clock()
        self.next_query = self.clock() + .025
        super()._transmit(payload)

    def _receive(self, msg):
        if self.error:
            return
        if msg.get_type() == 'HEARTBEAT':
            super()._receive(msg)
            if (msg.autopilot == self.proto.MAV_AUTOPILOT_PX4
                    and (msg.get_srcSystem(), msg.get_srcComponent()) == (self.sysid, 1)
                    and (not self.version2 or msg.base_mode & self.proto.MAV_MODE_FLAG_SAFETY_ARMED)):
                self.error = 'LAV2 需要 MAVLink 2 和锁定状态的飞控'
            return
        if (not self.version2 or msg.get_type() != 'TUNNEL'
                or (msg.get_srcSystem(), msg.get_srcComponent()) != (self.sysid, 1)
                or (msg.target_system, msg.target_component) != (HOST_SYS, HOST_COMP)
                or msg.payload_type != FOLD_REPORT):
            return
        s = decode(msg, self.sysid, FOLD_REPORT, FOLD_MAGIC)
        if s is None or msg.get_msgbuf()[0] != 0xfd or s.flags not in (0x17, 0x57):
            self.error = 'LAV2 状态无效、遥控器介入、地面许可丢失或飞控故障'
            return
        if self.epoch and self.epoch != s.mode_epoch:
            self.error = 'LAV2 授权 epoch 已改变'
            return
        if self.report and s.timestamp <= self.report.timestamp:
            if vars(s) != vars(self.report):
                self.error = 'LAV2 飞控状态时序异常'
            return
        self.report = s
        free = (s.ack_session_id, s.ack_sequence, s.flags) == (0, 0, 0x17)
        if self.phase in ('new', 'confirm') or (self.phase == 'claim' and free):
            if not free:
                self.error = 'LAV2 未确认履带控制源空闲'
            else:
                # Seed the epoch. A query never acknowledges our session.
                self.gate.observe(s, None)
            return
        if s.ack_session_id != self.gate.session_id or not s.ack_sequence:
            self.error = 'LAV2 控制会话已失效'
            return
        if self.phase == 'stopping' and s.ack_sequence < self.gate.sequence:
            return  # Reply may describe the previous tick, before stop was applied.
        self.gate.observe(s, None)
        if self.gate.reason:
            self.error = self.gate.reason
        elif self.phase == 'claim':
            self.phase = 'idle'
        elif self.phase == 'stopping':
            self.phase = 'finished'

    def poll(self):
        # A delayed reply must not hide an expired lease, even while idling.
        if self.phase in ('idle', 'running') and not self.error:
            self.error = super().reason
            if not self.error and self.clock() - self.command_at >= .120:
                self.error = 'LAV2 指令间隔超时'
        super().poll()
        if (not self.closed and not self.error and self.phase in ('idle', 'running')
                and self.clock() >= self.next_query):
            # The firmware lease includes the age of the echoed board sample.
            # Refresh that sample between 20 Hz ticks without renewing control.
            self._transmit(self.query)

    @property
    def reason(self):
        if self.error:
            return self.error + '，请重新启动控制器并输入 YES'
        if self.phase == 'finished':
            return 'LAV2 已确认禁用零速，下一次请重新启动控制器并输入 YES'
        if self.phase not in ('idle', 'running'):
            return 'LAV2 尚未完成授权'
        return super().reason

    def _wait_for(self, condition, timeout, failure, query=False):
        deadline = self.clock() + timeout
        next_query = self.clock() + .025
        while self.clock() < deadline:
            self.poll()
            if self.error:
                raise RuntimeError(self.error)
            if condition():
                return
            if query and self.clock() >= next_query:
                self._transmit(self.query)
                next_query = self.clock() + .025
            sleep(.002)
        raise RuntimeError(failure)

    def _query_free(self):
        self.poll()
        if self.error or self.clock() - self.heartbeat_at >= 2.5:
            raise RuntimeError(self.error or 'PX4 心跳已过期')
        previous = self.report
        self._transmit(self.query)
        self._wait_for(lambda: self.report is not previous, .45,
                       '未收到 LAV2 回报，请确认已刷入标定版地面固件', query=True)
        if self.clock() - self.heartbeat_at >= 2.5:
            raise RuntimeError('PX4 心跳已过期')

    def authorize(self):
        if self.phase != 'new' or self.error or self.closed:
            raise RuntimeError('本次控制器不能重复授权')
        try:
            self._wait_for(lambda: self.version2, 6., '未收到 PX4 心跳')
            self._query_free()
            self.epoch = self.report.mode_epoch
            self.phase = 'confirm'
            if not sys.stdin.isatty() or input(
                    'LAV2 地面控制源空闲。确认现场安全后输入 YES 授权本次路线，仍需单独 start：') != 'YES':
                raise RuntimeError('需要在交互终端输入 YES')
            # The operator and ROS initialization can take arbitrarily long.
            # Echo only the fresh challenge from the post-confirmation query.
            self._query_free()
            self.phase = 'claim'
            self._issue_command(0., 0., False)
            self._wait_for(lambda: self.phase == 'idle', .12,
                           'LAV2 未收到本会话禁用零速 ACK', query=True)
        except BaseException as exc:
            self.error = str(exc) or 'LAV2 授权中断'
            raise

    def reset(self):
        # Called from the separate ROS start service after route validation.
        self.poll()
        if self.phase == 'idle' and not self.reason:
            self.phase = 'running'

    def send(self, left, right, enable):
        self.poll()
        if self.closed or self.error or self.phase not in ('idle', 'running'):
            return
        if self.phase == 'running' and not enable:
            self.finish()
            return
        self._issue_command(left, right, enable and self.phase == 'running')
        if self.gate.reason and not self.error:
            self.error = self.gate.reason

    def finish(self):
        self.poll()
        if self.closed or self.error or self.phase not in ('idle', 'running'):
            return
        self.phase = 'stopping'
        self._issue_command(0., 0., False)
        try:
            self._wait_for(lambda: self.phase == 'finished', .12,
                           'LAV2 未确认停止，请检查履带', query=True)
        except RuntimeError as exc:
            self.error = str(exc)


def diagnose(link, probe=False, timeout=9.):
    """Heartbeat only by default. Probe can only send disabled zeros."""
    deadline = time.monotonic() + timeout
    next_probe = 0.
    announced = False
    while time.monotonic() < deadline:
        link.poll()
        if link.error:
            raise RuntimeError(link.error)
        if link.clock() - link.heartbeat_at < 2.5:
            if not announced:
                print(f'PX4 HEARTBEAT OK  sysid={link.sysid}  MAVLink={2 if link.version2 else 1}')
                announced = True
            if not probe:
                return
            if link.version2 and time.monotonic() >= next_probe:
                link.send(0., 0., False)
                next_probe = time.monotonic() + .05
            if link.report is not None:
                s = link.report
                if not link.reason:
                    print('USB ZERO ACK OK. Tracks disabled.')
                    return
                if not s.auto_permitted or s.fault_flags or not s.ground_mode or not s.rc_valid:
                    print(f'USB STATUS OK. ground={s.ground_mode} rc={s.rc_valid} '
                          f'permission={s.auto_permitted} disarmed={s.propulsion_inhibited} '
                          f'override={s.manual_override} fault={bool(s.fault_flags)}')
                    raise RuntimeError('No zero ACK. Drive remains inhibited.')
        time.sleep(.01)
    if link.seen_sysid is not None and link.seen_sysid != link.sysid:
        raise RuntimeError(f'PX4 sysid={link.seen_sysid}, check LAND_SYSID')
    raise RuntimeError(link.reason or 'USB test timed out')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('operation', choices=['usb', 'usb-probe'])
    args = parser.parse_args()
    try:
        link = UsbBridge.open()
        try:
            print('USB:', link.port.port)
            diagnose(link, args.operation == 'usb-probe')
        finally:
            # Do not send even a disabled TUNNEL from the heartbeat-only command.
            link.port.close()
    except ImportError as exc:
        sys.exit(f'{exc}. Install dependencies with /usr/bin/python3 -m pip install --user pymavlink pyserial')
    except (ValueError, RuntimeError, OSError) as exc:
        sys.exit(f'USB: {exc}')


if __name__ == '__main__':
    main()
