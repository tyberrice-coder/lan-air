"""One supervised, single-track bench pulse. No ROS, VIO or planner inputs."""
import argparse
import struct
import sys
from time import sleep
from typing import NamedTuple

from .usb_mavlink import HOST_COMP, HOST_SYS, REQUEST, UsbBridge


COMMAND, REPORT, MAGIC = 0xCA73, 0xCA74, b'LAB1'
RESPONSE = struct.Struct('<4sQQQIBBBhh')
READY, ACTIVE = 0x17, 0x57
NO_SAMPLE = -32768
PERIOD, PULSE_LIMIT = .030, .180
REASONS = {
    0: '允许台架测试',
    1: '未配置台架授权通道',
    2: '遥控输入无效',
    3: '飞控未确认处于锁定状态',
    4: '请检查地面构型、油门和其他摇杆',
    5: '通道映射冲突',
    6: '请先松开 CH2 并回中',
    7: '舵机模式、扭矩或读取异常，请切断驱动电源后检查',
    8: '总线写入或反馈异常，请切断驱动电源后检查',
    9: '本次点动结束，请松开 CH2 并回中',
    10: '时序或命令超时，请松开 CH2 并检查设备',
    11: 'CH2 已回中，点动前保持 CH2 正向，松开即撤销授权',
}


class Status(NamedTuple):
    stamp: int
    epoch: int
    session: int
    seq: int
    flags: int
    channel: int
    reason: int
    left: int
    right: int

    def describe(self):
        def peak(value):
            return '无采样' if value == NO_SAMPLE else str(value)
        return (f'CH{self.channel} flags={self.flags:#04x} reason={self.reason} '
                f'{REASONS.get(self.reason, "未知状态")}  '
                f'原始速度峰值 ID1={peak(self.left)} ID2={peak(self.right)}')


class BenchLink(UsbBridge):
    """Share USB discovery and parsing, never use the road controller's LAG1 codec."""

    def _receive(self, msg):
        if msg.get_type() == 'HEARTBEAT':
            super()._receive(msg)
            if (msg.autopilot == self.proto.MAV_AUTOPILOT_PX4 and
                    (msg.get_srcSystem(), msg.get_srcComponent()) == (self.sysid, 1)):
                self.armed = bool(msg.base_mode & self.proto.MAV_MODE_FLAG_SAFETY_ARMED)
            return
        if (not self.version2 or msg.get_type() != 'TUNNEL' or msg.get_msgbuf()[0] != 0xfd
                or (msg.get_srcSystem(), msg.get_srcComponent()) != (self.sysid, 1)
                or (msg.target_system, msg.target_component) != (HOST_SYS, HOST_COMP)
                or msg.payload_type != REPORT or msg.payload_length != RESPONSE.size):
            return
        magic, *fields = RESPONSE.unpack_from(bytes(msg.payload))
        status = Status(*fields)
        if magic != MAGIC or not status.stamp or not status.epoch:
            return
        if self.report and status.stamp <= self.report.stamp:
            if status.stamp < self.report.stamp:
                self.error = '飞控时钟回退，放开 CH2 后重新检查'
            return
        self.report = status
        self.received_at = self.clock()

    def close(self):
        self.closed = True
        self.port.close()

    def _wait(self, previous, timeout, query_again=False):
        deadline = self.clock() + timeout
        next_query = self.clock() + PERIOD
        while self.clock() < deadline:
            self.poll()
            if self.error:
                raise RuntimeError(self.error)
            if self.report is not previous:
                return self.report
            if query_again and self.clock() >= next_query:
                self._query()
                next_query = self.clock() + PERIOD
            sleep(.002)
        raise RuntimeError('没有新鲜 LAB1 回报，请检查台架专版固件和 air_ground_vehicle 模块')

    def _query(self):
        data = REQUEST.pack(MAGIC, 0, 0, 0, 0, 0, 0, 0)
        self.mav.tunnel_send(self.sysid, 1, COMMAND, len(data), data.ljust(128, b'\0'))

    def status(self):
        deadline = self.clock() + 6.
        while self.clock() < deadline:
            self.poll()
            if self.error:
                raise RuntimeError(self.error)
            if self.clock() - self.heartbeat_at < 2.5:
                if not self.version2:
                    raise RuntimeError('需要 MAVLink 2')
                previous = self.report
                self._query()
                return self._wait(previous, .5, query_again=True)
            sleep(.01)
        raise RuntimeError('没有匹配的 PX4 心跳，请先执行 bash land.sh usb')

    def _issue(self, side=None):
        self.seq += 1
        data = REQUEST.pack(MAGIC, self.gate.session_id, self.epoch, self.report.stamp,
                            self.seq, int(side == 'left'), int(side == 'right'), int(side is not None))
        self.mav.tunnel_send(self.sysid, 1, COMMAND, len(data), data.ljust(128, b'\0'))

    def _stop(self):
        # The reply to the stop itself may still describe the preceding pulse.
        previous = self.report
        self._issue()
        deadline = self.clock() + .20
        while self.clock() < deadline:
            s = self._wait(previous, .075, query_again=True)
            if (s.epoch, s.session, s.seq, s.flags, s.channel, s.reason) == (
                    self.epoch, self.gate.session_id, self.seq, READY, 2, 9):
                return s
            if s.epoch != self.epoch or s.reason not in (0, 9):
                raise RuntimeError(s.describe())
            previous = s
            sleep(PERIOD)
            self._query()
        raise RuntimeError('未收到本会话停止回执')

    def pulse(self, side, first):
        if first is not self.report or (first.flags, first.channel, first.reason) != (READY, 2, 0):
            raise RuntimeError('未获台架授权，请先检查 BENCH STATUS')
        if side not in ('left', 'right') or first.session or first.seq:
            raise RuntimeError('仅允许在无会话时选择单侧，请松开 CH2 并回中')
        self.seq, self.epoch = 0, first.epoch
        sent = {}
        ack = 0
        started = None
        active_ack = False
        handshake_deadline = self.clock() + .3
        # The board refreshes status on its own tick; don't consume the same
        # sample again immediately after the initial read-only query.
        sleep(PERIOD)
        try:
            while True:
                self.poll()
                s, now = self.report, self.clock()
                if self.error or now - self.heartbeat_at >= 2.5 or not self.version2 or self.armed:
                    raise RuntimeError(self.error or '飞控心跳失效或已解锁')
                if now - self.received_at >= .095:
                    raise RuntimeError('台架回报过期，请松开 CH2')
                if (s.channel != 2 or s.epoch != self.epoch or s.reason or
                        s.flags not in (READY, ACTIVE) or s.seq < ack):
                    raise RuntimeError(s.describe())
                if s.seq:
                    if s.session != self.gate.session_id or s.seq not in sent:
                        raise RuntimeError('飞控回执会话或序号不匹配')
                    when, moving = sent[s.seq]
                    if now - when >= .120 or (s.flags == ACTIVE) != moving:
                        raise RuntimeError('飞控回执超时或使能状态不匹配')
                    ack = s.seq
                    active_ack |= moving
                elif s.session or s.flags != READY:
                    raise RuntimeError('飞控未确认空闲')
                if started is None:
                    if now >= handshake_deadline:
                        raise RuntimeError('未收到零速握手回执')
                    if ack:
                        started = now
                        zero_seq = self.seq
                elif now >= started + PULSE_LIMIT or self.seq - zero_seq >= 6:
                    break
                previous = s
                self._issue(side if started is not None else None)
                sent[self.seq] = (now, started is not None)
                # During motion, any missing response must go straight to stop.
                self._wait(previous, .075, query_again=started is None)
                due = now + PERIOD
                if started is not None:
                    due = min(due, started + PULSE_LIMIT)
                sleep(max(0., due - self.clock()))
        finally:
            if started is not None:
                try:
                    final = self._stop()
                except Exception as exc:
                    raise RuntimeError(f'停止未确认，请松开 CH2 并切断驱动电源。{exc}') from exc
        if not active_ack:
            raise RuntimeError('已收到停止回执，但未确认点动命令')
        return final


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=['status', 'left', 'right'])
    args = parser.parse_args()
    try:
        link = BenchLink.open()
        try:
            first = link.status()
            print('BENCH STATUS', first.describe(), flush=True)
            if args.operation == 'status':
                return
            final = link.pulse(args.operation, first)
            print('BENCH STOP ACK', final.describe())
            print('回执只确认零速命令，请松开 CH2，并目视确认履带已经停止。')
            selected = final.left if args.operation == 'left' else final.right
            other = final.right if args.operation == 'left' else final.left
            if other == NO_SAMPLE:
                sys.exit('未收到另一侧速度反馈，请断电检查。')
            if other != 0:
                sys.exit('未选侧检测到非零速度，请断电检查两侧机构和舵机 ID。')
            if selected in (NO_SAMPLE, 0):
                sys.exit('所选舵机未检测到非零速度，不能确认已转动。')
            if (selected > 0) != (args.operation == 'left'):
                sys.exit('反馈方向与 CH11 预期不符，请断电核对左右 ID 和安装方向。')
        finally:
            link.close()
    except KeyboardInterrupt:
        sys.exit('点动中断，请松开 CH2 并检查实物，必要时切断驱动电源。')
    except (ImportError, ValueError, RuntimeError, OSError) as exc:
        sys.exit(f'BENCH: {exc}')


if __name__ == '__main__':
    main()
