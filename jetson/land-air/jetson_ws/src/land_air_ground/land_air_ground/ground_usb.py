"""CH11 G4 ground mode selection and synchronous, leased track control."""
import argparse
import math
import secrets
import struct
import sys
from typing import NamedTuple

from . import bench
from .usb_mavlink import REQUEST


COMMAND, REPORT, MAGIC = 0xCA81, 0xCA82, b'LGD4'
RESPONSE = struct.Struct('<4sQQQIBBBBhhhh')
STOP, MANUAL, JETSON = 0, 1, 2
MODES = {STOP: 'STOP', MANUAL: 'MANUAL', JETSON: 'JETSON'}
HALT, SELECT_MANUAL, SELECT_AUTO, FOLD, CLAIM, DRIVE, RELEASE = range(1, 8)
FOLDED, SBUS, STILL, LEASE, DISARMED, FAULT, MOVING, MANUAL_READY = (1, 2, 4, 8, 16, 32, 64, 128)
ACTIONS = {'halt': HALT, 'manual': SELECT_MANUAL, 'auto': SELECT_AUTO, 'fold': FOLD}
PROMPTS = {
    'manual': '切换至遥控驾驶，未折叠时机臂会自动下折。请先将摇杆回中、油门置低、选择地面模式。',
    'auto': '选择 Jetson 地面模式，后续需单独申请履带控制。',
    'fold': '机臂将下折至地面姿态，确认活动范围内无人、无阻挡。',
}
REASONS = {
    0: '正常', 2: 'SBUS 信号无效', 3: '未确认飞控锁定', 6: '遥控杆未回中',
    7: '舵机配置异常', 8: '总线或反馈异常', 10: '通信或控制超时',
    11: '等待摇杆回中', 12: '折叠中', 13: '折叠反馈异常', 15: '等待稳定',
    16: '检查地面模式和低油门', 19: '等待履带停稳', 24: '请先切换 STOP',
}


def confirm(word, description):
    if not sys.stdin.isatty() or input(
            f'{description}确认已拆桨、隔离旋翼动力、独立急停可用，输入 {word} > ') != word:
        raise RuntimeError('需要交互终端现场确认，已取消')


class Status(NamedTuple):
    stamp: int
    epoch: int
    session: int
    seq: int
    mode: int
    reason: int
    flags: int
    fault_id: int
    pos3: int
    pos4: int
    speed1: int
    speed2: int

    def stopped(self):
        return bool(self.flags & STILL) and not self.flags & MOVING and self.speed1 == self.speed2 == 0

    def describe(self, name='G4'):
        def value(n):
            return '无反馈' if n == bench.NO_SAMPLE else str(n)
        return (f'{name} mode={MODES.get(self.mode, "未知")} reason={self.reason} '
                f'{REASONS.get(self.reason, "检查飞控")} flags={self.flags:#04x} fault_id={self.fault_id} '
                f'折叠={int(bool(self.flags & FOLDED))} SBUS={int(bool(self.flags & SBUS))} '
                f'停稳={int(self.stopped())} lease={int(bool(self.flags & LEASE))} '
                f'遥控就绪={int(bool(self.flags & MANUAL_READY))} '
                f'位置 ID3={value(self.pos3)} ID4={value(self.pos4)} '
                f'速度 ID1={value(self.speed1)} ID2={value(self.speed2)}')


class GroundLink(bench.BenchLink):
    """Reuse the strict MAVLink peer, source, channel and monotonic stamp checks."""
    wire_command, wire_report, wire_magic = COMMAND, REPORT, MAGIC
    label = 'G4'
    wire_response, status_type = RESPONSE, Status
    diagnostics = '，请确认已运行 G4 地面固件'
    recover = '检查急停和飞控'

    def pulse(self, *args):
        raise RuntimeError('G4 不接受台架点动协议')

    def check(self, s, reasons=(0,)):
        if self.error or self.closed or not self.version2 or self.armed or self.clock()-self.heartbeat_at >= 2.5:
            raise RuntimeError(self.error or f'{self.label} 心跳失效或已解锁')
        if (not s.flags & DISARMED or s.flags & FAULT or s.fault_id or
                (reasons is not None and s.reason not in reasons)):
            raise RuntimeError(s.describe())

    def sample(self, deadline):
        """Query the last published state. A command is never retransmitted."""
        previous = self.report
        next_query = self.clock()
        while self.clock() < deadline:
            self.poll()
            if self.error or self.closed:
                raise RuntimeError(self.error or f'{self.label} USB 已关闭')
            if self.report is not previous:
                return self.report
            if self.clock() >= next_query:
                self._query()
                next_query = self.clock() + .008
            bench.sleep(.001)
        raise RuntimeError(f'{self.label} 状态或命令回执超时')

    def exchange(self, s, op, session, seq, left=0, right=0):
        if s is not self.report or (op != HALT and self.clock() - self.received_at >= .100):
            raise RuntimeError('飞控反馈已过期')
        deadline = (self.clock() if op == HALT else self.received_at) + .120
        data = REQUEST.pack(self.wire_magic, session, s.epoch, s.stamp, seq, left, right, op)
        self.mav.tunnel_send(self.sysid, 1, self.wire_command, len(data), data.ljust(128, b'\0'))
        while self.clock() < deadline:
            ack = self.sample(deadline)
            if (ack.session, ack.seq) == (session, seq):
                if (ack.epoch != s.epoch) != (op in (HALT, SELECT_MANUAL, SELECT_AUTO)):
                    raise RuntimeError(f'{self.label} 模式未按要求切换。{ack.describe()}')
                return ack
            # The receive hook replies before the next board control cycle.
            # After a missing drive ACK, the pre-HALT state can be newer than
            # our last sample. Only the matching new STOP receipt ends HALT.
            if op != HALT and (ack.epoch, ack.session, ack.seq) != (s.epoch, s.session, s.seq):
                raise RuntimeError(f'{self.label} 控制会话或序号不匹配。{ack.describe()}')
            bench.sleep(.005)
        raise RuntimeError(f'未确认 {self.label} 命令')

    def wait_state(self, ack, mode, ready, timeout, reasons):
        deadline = self.clock() + timeout
        s = ack
        while True:
            if mode != STOP:
                self.check(s, reasons)
            if (s.epoch, s.session, s.seq, s.mode) != (ack.epoch, ack.session, ack.seq, mode):
                raise RuntimeError(f'模式或控制会话已改变。{s.describe()}')
            if ready(s):
                return s
            if self.clock() >= deadline:
                raise RuntimeError(f'等待飞控状态超时。{s.describe()}')
            bench.sleep(.020)
            s = self.sample(min(deadline, self.clock() + .100))

    def halt(self, first=None):
        if first is None:
            # A lost response must not suppress the stop frame. The board's
            # HALT mailbox accepts the last challenge even if publication stops.
            self.poll()
            first = self.report
        if first is None:
            raise RuntimeError(f'未收到 {self.label} 飞控状态')
        ack = self.exchange(first, HALT, secrets.randbits(64) or 1, 1)
        return self.wait_state(ack, STOP, lambda s: s.stopped() and not s.flags & LEASE,
                               .5, ())

    def abort(self):
        try:
            self.halt()
        except Exception as exc:
            raise RuntimeError(f'停车未确认，请立即使用独立急停并切断驱动动力。{exc}') from exc

    def action(self, name):
        first = self.status()
        if name == 'board':
            return first
        if name == 'halt':
            return self.halt(first)
        op = ACTIONS[name]
        before = JETSON if op == FOLD else STOP
        target = MANUAL if op == SELECT_MANUAL else JETSON

        def preflight(s):
            # STOP may still show the preceding revocation reason. Faults
            # and loss of the disarmed flag are always blocking.
            self.check(s, None if before == STOP else (0,))
            if (s.epoch != first.epoch or s.mode != before or s.flags & LEASE or not s.stopped()
                    or (target == MANUAL and not s.flags & SBUS)):
                raise RuntimeError(f'需要 {MODES[before]} 停稳且无控制会话。{s.describe()}')

        def ready(s):
            if s.flags & (LEASE | MOVING):
                raise RuntimeError('模式确认前已出现速度命令或其他控制会话')
            if s.reason or not s.stopped():
                return False
            if op == SELECT_AUTO:
                return True
            return s.flags & FOLDED and (target != MANUAL or s.flags & MANUAL_READY and s.flags & SBUS)

        preflight(first)
        print(first.describe(), flush=True)
        confirm(name.upper(), PROMPTS[name])
        current = self.status()
        preflight(current)
        try:
            ack = self.exchange(current, op, secrets.randbits(64) or 1, 1)
            return self.wait_state(ack, target, ready, 5., (0,) if op == SELECT_AUTO else (0, 12, 15))
        except BaseException:
            self.abort()
            raise


class GroundOutput:
    """One physical G4 USB link, with a new claim for each explicit start."""
    @classmethod
    def open(cls, cfg):
        link = GroundLink.open()
        try:
            return cls(link, cfg)
        except BaseException:
            link.close()
            raise

    def __init__(self, link, cfg):
        self.link = link
        self.failed = self.owned = False
        self.limit = cfg.max_track_mps
        self.gains = (cfg.left_counts_per_mps, cfg.right_counts_per_mps)
        if (cfg.calibrated is not True or
                any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0
                    for v in (self.limit, *self.gains)) or
                self.limit > .12 or max(self.gains)*self.limit > 1000):
            raise ValueError('请实测履带标定，限速不超过 0.12 m/s 且原始速度不超过 1000')
        state = link.status()
        self.epoch = state.epoch
        self._idle(state)
        print(state.describe(), flush=True)
        confirm('GROUND', '授权本次 Jetson 地面导航，确认移动范围安全。')

    def _idle(self, s):
        self.link.check(s)
        if (s.mode != JETSON or s.epoch != self.epoch or not s.flags & FOLDED or
                s.flags & LEASE or not s.stopped()):
            raise RuntimeError(f'需要 JETSON 模式、折叠到位、停稳且无会话。{s.describe()}')

    def _lease(self, s):
        self.link.check(s)
        if (s.mode != JETSON or s.epoch != self.epoch or not s.flags & FOLDED or
                not s.flags & LEASE or (s.session, s.seq) != (self.session, self.seq)):
            raise RuntimeError(f'履带控制权失效。{s.describe()}')

    def _fail(self):
        self.failed, self.owned = True, False
        self.link.abort()

    def poll(self):
        """Drain normal telemetry while the operator is selecting a goal."""
        self.link.poll()
        if self.link.error or self.link.closed:
            self.failed = True
            if self.owned:
                self._fail()
            raise RuntimeError(self.link.error or 'USB 已关闭')

    def acquire(self):
        if self.failed or self.link.closed:
            raise RuntimeError('需要检查实机并重新启动')
        try:
            if self.owned:
                raise RuntimeError('重复申请履带控制权')
            s = self.link.status()
            self._idle(s)
            self.session, self.seq = secrets.randbits(64) or 1, 1
            self.last = self.link.received_at
            self.owned = True
            ack = self.link.exchange(s, CLAIM, self.session, self.seq)
            self._lease(ack)
            if not ack.stopped():
                raise RuntimeError('零速握手时履带未停稳')
        except BaseException:
            self.failed = True
            if self.owned:
                self._fail()
            raise

    def _next(self, op, left=0, right=0):
        # Bound age from the challenge used for the preceding command, not
        # from its later ACK. No claim is renewed by a read-only query.
        deadline = self.last + .125
        s = self.link.sample(deadline)
        self._lease(s)
        if self.link.clock() >= deadline or self.seq >= 0xffffffff:
            raise RuntimeError('G4 控制周期超时或序号耗尽')
        self.last = self.link.received_at
        self.seq += 1
        return self.link.exchange(s, op, self.session, self.seq, left, right)

    def send(self, left_mps, right_mps):
        if not self.owned or self.failed:
            raise RuntimeError('未取得履带控制权')
        try:
            if any(not math.isfinite(v) or abs(v) > self.limit for v in (left_mps, right_mps)):
                raise ValueError('履带速度超出标定范围')
            left, right = round(left_mps*self.gains[0]), -round(right_mps*self.gains[1])
            ack = self._next(DRIVE, left, right)
            self._lease(ack)
            if bool(ack.flags & MOVING) != bool(left or right):
                raise RuntimeError('速度命令回执不匹配')
        except BaseException:
            self._fail()
            raise

    def release(self):
        if not self.owned:
            return
        try:
            ack = self._next(RELEASE)
            self.link.wait_state(ack, JETSON, lambda s: s.stopped() and not s.flags & LEASE, .5, (0,))
            self.owned = False
        except BaseException:
            self._fail()
            raise

    def close(self):
        try:
            self.release()
        finally:
            self.link.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['board', *ACTIONS])
    op = parser.parse_args().action
    try:
        link = GroundLink.open()
        try:
            print(link.action(op).describe())
        finally:
            link.close()
    except (KeyboardInterrupt, EOFError, ImportError, OSError, ValueError, RuntimeError) as exc:
        sys.exit(f'G4 {op} 未确认，请检查实机，必要时立即断开驱动电源。{exc}')


if __name__ == '__main__':
    main()
