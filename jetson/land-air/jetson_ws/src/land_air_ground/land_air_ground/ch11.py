"""One operator-confirmed ground action on CH11-USB1 over MAVLink 2 USB."""
import argparse
import secrets
import signal
import struct
import sys
from time import sleep
from typing import NamedTuple

from .usb_mavlink import HOST_COMP, HOST_SYS, UsbBridge


MAGIC = b'CJ11'
COMMAND, REPORT = 0xCA91, 0xCA92
REQUEST = struct.Struct('<4sQQB')
RESPONSE = struct.Struct('<4sQQQBBBBB')
QUERY, STOP, CLAIM, KEEP = 0, 1, 2, 10
ACTIONS = {'fold': 3, 'left-track': 4, 'right-track': 5,
           'forward': 6, 'back': 7, 'left': 8, 'right': 9}
IDLE, WAIT, READY, ACTIVE, ENDING, DONE, ABORTED = range(7)
FREE = (IDLE, DONE, ABORTED)
PHASES = ('原版控制', '申请中', '就绪', '执行中', '收尾中', '已交回原版', '拒绝或中止，原版控制')
REASONS = ('正常', '机构模块未启动或停更', '未确认锁定', '遥控信号丢失', '检查地面档和油门',
           '遥控杆未回中', '忙或申请无效', '超时', '撤销', '串口未就绪', '遥控状态变化')
RADIO = ('未见', '有效', '失联')


class State(NamedTuple):
    ticket: int
    stamp: int
    owner: int
    phase: int
    reason: int
    rc: int
    kind: int
    acks: int

    def describe(self):
        return (f'CH11-USB1 phase={self.phase} {PHASES[self.phase]} '
                f'reason={self.reason} {REASONS[self.reason]} 遥控={RADIO[self.rc]} '
                f'kind={self.kind} acks={self.acks:#04x}')

    def check_idle(self):
        # DONE / ABORTED may show a previous command's reason for two seconds.
        if self.phase not in FREE or self.rc == 2 or (self.phase == IDLE and self.reason):
            raise RuntimeError('接管条件不满足。' + self.describe())


def confirm(name):
    word = 'FOLD' if name == 'fold' else 'JOG'
    detail = '机臂活动范围已清空' if name == 'fold' else '目视确认机臂已下折到位，履带已停'
    if not sys.stdin.isatty() or input(
            f'单次 {name}。确认已拆桨、隔离旋翼动力、架空履带、独立急停可用，{detail}。输入 {word} > ') != word:
        raise RuntimeError('需要交互终端现场确认，已取消')


class Client(UsbBridge):
    armed = None
    ticket = 0
    sent = 0.

    def close(self):
        # No legacy motion packet on close or board query.
        self.closed = True
        self.port.close()

    def send(self, *args):
        raise RuntimeError('CH11-USB1 不提供连续车速接口')

    def _receive(self, msg):
        if (msg.get_srcSystem(), msg.get_srcComponent()) != (self.sysid, 1):
            return
        if msg.get_type() == 'HEARTBEAT' and msg.autopilot == self.proto.MAV_AUTOPILOT_PX4:
            super()._receive(msg)
            self.armed = bool(msg.base_mode & self.proto.MAV_MODE_FLAG_SAFETY_ARMED)
            return
        if (not self.version2 or msg.get_type() != 'TUNNEL' or msg.get_msgbuf()[0] != 0xFD
                or (msg.target_system, msg.target_component) != (HOST_SYS, HOST_COMP)
                or (msg.payload_type, msg.payload_length) != (REPORT, RESPONSE.size)):
            return
        magic, *fields = RESPONSE.unpack_from(bytes(msg.payload))
        state = State(*fields)
        if magic != MAGIC or not self.ticket or state.ticket != self.ticket or not state.stamp:
            return
        if self.report and state.stamp <= self.report.stamp:
            if state.stamp < self.report.stamp:
                self.error = '飞控时钟回退'
            return
        if (state.phase >= len(PHASES) or state.reason >= len(REASONS)
                or state.rc >= len(RADIO) or state.acks & ~63):
            self.error = '飞控回包字段无效'
            return
        self.report = state

    def _check(self, disarmed):
        if self.error or self.closed:
            raise RuntimeError(self.error or 'USB 已关闭')
        if not self.version2 or self.clock() - self.heartbeat_at >= 2.5:
            raise RuntimeError('需要匹配的 PX4 MAVLink 2 心跳')
        if disarmed and self.armed is not False:
            raise RuntimeError('飞控未确认锁定，拒绝 Jetson 动作')

    def _exchange(self, op, control=False):
        # One request in flight. Do not replay motion on a missed reply.
        self.poll()
        previous = self.report
        started = self.clock()
        if op != STOP:
            self._check(control)
        challenge = 0
        if op not in (QUERY, STOP):
            if (previous is None or previous.ticket != self.ticket
                    or started - self.sent >= .120):
                raise RuntimeError('已错过飞控时限')
            challenge = previous.stamp
        self.sent = started
        body = REQUEST.pack(MAGIC, self.ticket, challenge, op)
        self.mav.tunnel_send(self.sysid, 1, COMMAND, len(body), body.ljust(128, b'\0'))
        deadline = started + (.120 if control else .5)
        while self.clock() < deadline:
            self.poll()
            self._check(control)
            if self.report is not previous and self.clock() < deadline:
                return self.report
            sleep(.001)
        raise RuntimeError('未及时收到 CH11-USB1 回包，请核对固件和 USB 独占')

    def stop(self):
        # A separate ticket prevents a delayed motion reply from confirming STOP.
        self.ticket = secrets.randbits(64) or 1
        state = self._exchange(STOP)
        end = self.clock() + 1.5
        while state.phase not in FREE:
            if self.clock() >= end:
                raise RuntimeError('Jetson 权限撤销未确认')
            sleep(.035)
            state = self._exchange(QUERY)
        return state

    def _perform(self, kind):
        state = self._exchange(CLAIM, True)
        end = self.clock() + 2.5
        while True:
            if state.owner != self.ticket or state.phase not in (WAIT, READY):
                raise RuntimeError('接管未确认。' + state.describe())
            if state.phase == READY:
                if state.reason or state.rc == 2:
                    raise RuntimeError(state.describe())
                break
            if self.clock() >= end:
                raise RuntimeError('等待接管超时')
            sleep(.035)
            state = self._exchange(QUERY, True)

        state = self._exchange(kind, True)
        end = self.clock() + 1.2
        while True:
            if (state.owner != self.ticket or state.kind != kind or state.reason
                    or state.rc == 2 or state.phase not in (ACTIVE, ENDING, DONE)):
                raise RuntimeError('动作未正常完成。' + state.describe())
            if state.phase == DONE:
                return state
            if self.clock() >= end:
                raise RuntimeError('等待交回原版控制超时')
            sleep(max(0., self.sent + .040 - self.clock()))
            state = self._exchange(KEEP if state.phase == ACTIVE else QUERY, True)

    def action(self, name):
        deadline = self.clock() + 6.
        while not self.error and self.clock() - self.heartbeat_at >= 2.5 and self.clock() < deadline:
            self.poll()
            sleep(.01)
        self._check(name in ACTIONS)
        if name == 'stop':
            return self.stop()
        self.ticket = secrets.randbits(64) or 1
        first = self._exchange(QUERY)
        if name == 'board':
            return first
        first.check_idle()
        print(first.describe(), flush=True)
        confirm(name)
        current = self._exchange(QUERY, True)
        current.check_idle()
        if current.rc != first.rc:
            raise RuntimeError('确认期间控制状态改变。' + current.describe())
        try:
            return self._perform(ACTIONS[name])
        except BaseException:
            try:
                self.stop()
            except Exception as exc:
                raise RuntimeError(f'撤销未确认，立即核实停转，必要时独立断电。{exc}') from exc
            raise


def interrupted(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('action', choices=['board', 'stop', *ACTIONS])
    name = parser.parse_args().action
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupted)
    try:
        client = Client.open()
        try:
            state = client.action(name)
            print(state.describe(), '飞控已解锁' if client.armed else '飞控未解锁')
            if name == 'stop':
                print('Jetson 无控制权。遥控及已发出的机臂位置目标不受此命令控制。')
            if name in ACTIONS:
                bits = 0x30 if name == 'fold' else 0x0F
                print('舵机写应答齐全。' if state.acks & bits == bits else '舵机写应答不全，机构仍可能已动作。')
            if name != 'board':
                print('USB 回包不能证明实际到位或停转。请现场核实，未停立即独立断电。')
        finally:
            client.close()
    except (KeyboardInterrupt, EOFError, ImportError, OSError, RuntimeError, ValueError) as exc:
        sys.exit(f'CH11-USB1 {name} 未完成。{exc} 请核实实机，未停立即独立断电。')


if __name__ == '__main__':
    main()
