"""CH11-USB5, one confirmed ground action at a time. USB1 supports diagnostics only."""
import argparse
import select
import secrets
import signal
import struct
import sys
from time import sleep
from typing import NamedTuple

from .usb_mavlink import HOST_COMP, HOST_SYS, UsbBridge
from .ch11_cancel import CancelGuard


MAGIC = b'CJ11'
COMMAND, REPORT = 0xCA91, 0xCA92
REQUEST = struct.Struct('<4sQQB')
LEGACY = struct.Struct('<4sQQQBBBBB')
RESPONSE = struct.Struct('<4sQQQ7BHB' + 'BBhhh' * 2)
USB3 = struct.Struct('<4sQQQ7BHB' + 'BBhhhhh' * 2 + 'hhH')
USB4 = struct.Struct(USB3.format + 'H')
USB5 = struct.Struct(USB4.format + 'H')
API5 = 0x0501
CAL = {'forward': 14, 'left': 15, 'right': 16}
AMOUNTS = (1000, 1500, 2000, 2500)
FIXED = 13
MAX_SPEED = 2500
QUERY, STOP, CLAIM, KEEP, ENABLE, INSPECT = 0, 1, 2, 10, 11, 12
ACTIONS = {'fold': 3, 'left-track': 4, 'right-track': 5,
           'forward': 6, 'back': 7, 'left': 8, 'right': 9}
IDLE, WAIT, READY, ACTIVE, ENDING, DONE, ABORTED = range(7)
FREE = (IDLE, DONE, ABORTED)
PHASES = ('空闲', '申请中', '就绪', '执行中', '收尾中', '本次命令结束', '拒绝或中止')
REASONS = ('正常', '机构模块未启动或停更', '未确认锁定', '遥控信号丢失', '检查地面档和油门',
           '遥控杆未回中', '忙或申请无效', '超时', '撤销', '串口未就绪', '遥控状态变化')
RADIO = ('未见', '有效', '失联')
ROUTES = ('无有效遥控输入', '原版已处理遥控帧', '等新遥控帧', '等 CH3 低位',
          '等 CH1/2 回中', 'Jetson 占用或收尾', '等原版处理新遥控帧')


class Wheel(NamedTuple):
    mode: int
    torque: int
    goal: int
    speed: int
    peak: int
    first: int = -32768
    last: int = -32768

    def describe(self, index):
        if self.speed == -32768:
            return f'ID{index} 未取得有效读回'
        peak = '' if self.peak == -32768 else f' 实速峰值={self.peak}'
        positions = '' if self.first == -32768 else f' 位置采样={self.first}→{self.last}'
        return f'ID{index} 模式={self.mode} 扭矩使能={self.torque} 目标速度={self.goal} 实速={self.speed}{peak}{positions}'


class State(NamedTuple):
    ticket: int
    stamp: int
    owner: int
    phase: int
    reason: int
    rc: int
    kind: int
    acks: int
    manual: int = -1
    route: int = 0
    frames: int = 0
    pending: int = 0
    wheels: tuple = ()
    rc_left: int = -32768
    rc_right: int = -32768
    amount: int = -1
    run_ms: int = -1
    api: int = 0

    def describe(self):
        version = 5 if self.api == API5 else 4 if self.run_ms >= 0 else 3 if self.amount >= 0 else (1 if self.manual < 0 else 2)
        path = ('旧版无法验证交回' if version == 1 else
                f'Jetson禁止={self.manual} {ROUTES[self.route]} 遥控处理计数={self.frames}')
        return (f'CH11-USB{version} phase={self.phase} {PHASES[self.phase]} '
                f'reason={self.reason} {REASONS[self.reason]} 遥控={RADIO[self.rc]} '
                f'kind={self.kind} acks={self.acks:#04x} {path}')

    def feedback(self):
        return ' | '.join(w.describe(i) for i,w in enumerate(self.wheels, 1))

    def check_idle(self):
        # DONE / ABORTED may show a previous command's reason for two seconds.
        if self.phase not in FREE or self.rc == 2 or (self.phase == IDLE and self.reason):
            raise RuntimeError('接管条件不满足。' + self.describe())


def confirm(name, guard=None, *, calibration=''):
    def read(prompt):
        if guard is None:
            return input(prompt)
        print(prompt, end='', flush=True)
        while True:
            ready = select.select([sys.stdin, guard], [], [])[0]
            guard.check()
            if sys.stdin in ready:
                return input()
    if name == 'calibrate':
        if not calibration or not sys.stdin.isatty() or read(
                f'单次 {calibration}，3 秒。确认已拆桨、隔离旋翼动力、机臂下折到位、遥控回中、'
                '独立急停在手、履带架空或场地已清空。输入 RUN3 > ') != 'RUN3':
            raise RuntimeError('已取消标定')
        return
    if name == 'fixed':
        if not sys.stdin.isatty() or read(
                '仅一次，前进幅值 1000，持续 3 秒。确认已拆桨、隔离旋翼动力、机臂下折到位、'
                '遥控回中、独立急停在手、履带架空或前方和两侧留足空地。输入 RUN3 > ') != 'RUN3':
            raise RuntimeError('已取消标定')
        return
    if name == 'probe':
        if not sys.stdin.isatty() or read('只读心跳测试，不申请控制。请等 5 秒再输入 CHECK > ') != 'CHECK':
            raise RuntimeError('只读测试已取消')
        return
    word = 'FOLD' if name == 'fold' else 'JOG'
    detail = '机臂活动范围已清空' if name == 'fold' else '目视确认机臂已下折到位，履带已停'
    if not sys.stdin.isatty() or read(
            f'单次 {name}。确认已拆桨、隔离旋翼动力、架空履带、独立急停可用，{detail}。输入 {word} > ') != word:
        raise RuntimeError('需要交互终端现场确认，已取消')


class Client(UsbBridge):
    amount = 200
    guard = None
    armed = None
    ticket = 0
    sent = 0.

    def close(self):
        # No legacy motion packet on close or board query.
        self.closed = True
        self.port.close()

    def send(self, *args):
        raise RuntimeError('CH11 不提供连续车速接口')

    def _receive(self, msg):
        if (msg.get_srcSystem(), msg.get_srcComponent()) != (self.sysid, 1):
            return
        if msg.get_type() == 'HEARTBEAT' and msg.autopilot == self.proto.MAV_AUTOPILOT_PX4:
            super()._receive(msg)
            self.armed = bool(msg.base_mode & self.proto.MAV_MODE_FLAG_SAFETY_ARMED)
            return
        if (not self.version2 or msg.get_type() != 'TUNNEL' or msg.get_msgbuf()[0] != 0xFD
                or (msg.target_system, msg.target_component) != (HOST_SYS, HOST_COMP)
                or msg.payload_type != REPORT or msg.payload_length not in (LEGACY.size, RESPONSE.size, USB3.size, USB4.size, USB5.size)):
            return
        fmt = {LEGACY.size: LEGACY, RESPONSE.size: RESPONSE, USB3.size: USB3, USB4.size: USB4, USB5.size: USB5}[msg.payload_length]
        magic, *fields = fmt.unpack_from(bytes(msg.payload))
        if fmt is LEGACY:
            state = State(*fields)
        elif fmt in (USB3, USB4, USB5):
            state = State(*fields[:12], (Wheel(*fields[12:19]), Wheel(*fields[19:26])), *fields[26:])
        else:
            state = State(*fields[:12], (Wheel(*fields[12:17]), Wheel(*fields[17:])))
        if magic != MAGIC or not self.ticket or state.ticket != self.ticket or not state.stamp:
            return
        if self.report and state.stamp <= self.report.stamp:
            if state.stamp < self.report.stamp:
                self.error = '飞控时钟回退'
            return
        if ((fmt is USB5 and state.api != API5) or state.phase >= len(PHASES) or state.reason >= len(REASONS)
                or state.rc >= len(RADIO) or state.acks & ~63 or state.manual > 1
                or state.route >= len(ROUTES) or state.pending > 3):
            self.error = '飞控回包字段无效'
            return
        self.report = state

    def _check(self, disarmed):
        if disarmed and self.guard:
            self.guard.check()
        if self.error or self.closed:
            raise RuntimeError(self.error or 'USB 已关闭')
        if self.heartbeat_at == -float('inf'):
            raise RuntimeError(f'未收到 PX4 心跳，目标 sysid={self.sysid}，请检查 USB 设备和串口占用')
        if not self.version2:
            raise RuntimeError('收到 PX4 心跳，但协议不是 MAVLink 2')
        if self.clock() - self.heartbeat_at >= 2.5:
            raise RuntimeError('已超过 2.5 秒没有新的 PX4 心跳')
        if disarmed and self.armed is not False:
            raise RuntimeError('飞控未确认锁定，拒绝 Jetson 动作')

    def _after_confirmation(self):
        # input() can take seconds. No claim exists. Discard queued telemetry
        # and partial frames, preserving sequence and the board clock check.
        self.port.reset_input_buffer()
        seq = self.mav.seq
        self.mav = self.proto.MAVLink(self, srcSystem=HOST_SYS, srcComponent=HOST_COMP)
        self.mav.robust_parsing = True
        self.mav.seq = seq
        self.heartbeat_at = -float('inf')
        self.armed = None
        self.version2 = False
        self.next_heartbeat = 0.
        start = self.clock()
        while self.clock() - start < 2.5:
            if self.guard:
                self.guard.check()
            self.poll()
            if self.error or self.closed or self.heartbeat_at >= start:
                self._check(True)
                if self.clock() - start < 2.5:
                    return self.heartbeat_at - start
                break
            sleep(.005)
        raise RuntimeError('确认后 2.5 秒内未收到新的 PX4 心跳，未申请控制，未发送动作')

    def _exchange(self, op, control=False, *, fixed_enable=False, planned=None):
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
        if planned is not None or op in CAL.values():
            if ((planned is not None and (op != ENABLE or planned not in CAL.values()))
                    or fixed_enable or not control or previous.api != API5
                    or previous.manual != 1 or previous.rc != 1 or self.amount not in AMOUNTS):
                raise RuntimeError('USB5 单次标定授权、方向或幅值无效')
            body += struct.pack('<H', self.amount)
            if planned is not None:
                body += struct.pack('B', planned)
        elif fixed_enable or op == FIXED:
            if ((fixed_enable and op != ENABLE) or not control or self.amount != 1000 or
                    previous.run_ms < 0 or previous.manual != 1 or previous.rc != 1):
                raise RuntimeError('USB4 单次授权或幅值无效')
            body += struct.pack('<H', 1000)
        elif 4 <= op <= 9 and previous.amount >= 0:
            body += struct.pack('<H', self.amount)
        self.mav.tunnel_send(self.sysid, 1, COMMAND, len(body), body.ljust(128, b'\0'))
        deadline = started + (.120 if control else .5)
        while self.clock() < deadline:
            self.poll()
            self._check(control)
            if self.report is not previous and self.clock() < deadline:
                return self.report
            sleep(.001)
        raise RuntimeError('未及时收到 CH11 回包，请核对固件和 USB 独占')

    def stop(self, verify=False):
        # A separate ticket prevents a delayed motion reply from confirming STOP.
        self.ticket = secrets.randbits(64) or 1
        state = self._exchange(STOP)
        end = self.clock() + 1.5
        while state.phase not in FREE:
            if self.clock() >= end:
                raise RuntimeError('Jetson 权限撤销未确认')
            sleep(.035)
            state = self._exchange(QUERY)
        if state.manual == 0:
            raise RuntimeError('飞控未确认禁止 Jetson 新动作')
        if verify and state.manual == 1 and state.rc == 1:
            count = state.frames
            end = self.clock() + 2.0
            while self.clock() < end:
                sleep(.07)
                state = self._exchange(QUERY)
                if state.manual != 1:
                    raise RuntimeError('Jetson 禁止标志已变化')
                if state.rc != 1 or (state.route == 1 and state.frames != count):
                    break
            if state.rc == 1 and (state.route != 1 or state.frames == count):
                raise RuntimeError('Jetson 已禁止，尚未确认原版接收新帧。' + state.describe())
        return state

    def _perform(self, kind, on_zero=None):
        timed = kind == FIXED or kind in CAL.values()
        state = self._exchange(CLAIM, True)
        end = self.clock() + 2.5
        while True:
            if (state.owner != self.ticket or state.phase not in (WAIT, READY) or
                    (kind in CAL.values() and state.api != API5) or
                    (timed and (state.rc != 1 or state.manual != 1 or state.run_ms != 0))):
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
        end = self.clock() + (4.3 if timed else 2.0)
        last_active = self.sent
        while True:
            if (state.owner != self.ticket or state.kind != kind or state.reason
                    or (kind in CAL.values() and state.api != API5)
                    or (timed and (state.rc != 1 or state.manual != 1
                                   or state.run_ms < 0 or state.amount != self.amount))
                    or (4 <= kind <= 9 and state.amount >= 0 and state.amount != self.amount)
                    or state.rc == 2 or state.phase not in (ACTIVE, ENDING, DONE)):
                raise RuntimeError('动作未正常完成。' + state.describe() + ' ' + state.feedback())
            if state.phase == ACTIVE:
                last_active = self.sent
            elif on_zero is not None and state.run_ms > 0:
                # First observation of the board starting the zero-speed sequence.
                on_zero(self.clock() - last_active)
                on_zero = None
            if state.phase == DONE:
                return state
            if self.clock() >= end:
                raise RuntimeError('等待交回原版控制超时')
            sleep(max(0., self.sent + .040 - self.clock()))
            state = self._exchange(KEEP if state.phase == ACTIVE else QUERY, True)

    def _inspect(self):
        s = self._exchange(INSPECT, True)
        if s.pending != 3:
            raise RuntimeError('飞控未接受读回请求。' + s.describe())
        deadline = self.clock() + 3.
        while s.pending and self.clock() < deadline:
            sleep(.06)
            s = self._exchange(QUERY, True)
        if s.pending or s.phase not in FREE or s.manual < 0:
            raise RuntimeError('读回未完成。' + s.describe())
        return s

    def _meter(self, state):
        if state.amount < 0:
            raise RuntimeError('meter 需要 CH11-USB3 固件')
        if state.manual != 1:
            raise RuntimeError('请先执行 bash ch11.sh stop 禁止 Jetson 申请动作')
        print('15 秒只读观察。保持 CH1 居中，履带架空，CH2 轻推至目视刚转即回中。', flush=True)
        start = last_new = self.clock()
        last_frame, pair = state.frames, None
        seen_motion = False
        while self.clock() - start < 15.:
            sleep(.06)
            state = self._exchange(QUERY, True)
            if (state.manual != 1 or state.rc != 1 or state.phase not in FREE or
                    state.reason not in (0, 5) and state.phase == IDLE):
                raise RuntimeError('遥控输入或控制状态不满足观测条件。' + state.describe())
            if state.frames != last_frame and state.route == 1:
                last_new, last_frame = self.clock(), state.frames
                current = (state.rc_left, state.rc_right)
                if -32768 in current:
                    raise RuntimeError('原版当前不在地面档')
                if current != pair:
                    pair = current
                    straight = pair[0] == -pair[1]
                    hint = f'直行幅值={abs(pair[0])}' if straight else '非直行'
                    print(f'{last_new-start:5.2f}s  原版目标 ID1={pair[0]:+d} ID2={pair[1]:+d} {hint}', flush=True)
                    seen_motion |= straight and pair[0] != 0
            if self.clock() - last_new > 1.5:
                raise RuntimeError('原版没有持续处理新遥控帧，停止观测')
        if pair != (0, 0):
            raise RuntimeError('最后一次原版目标非零，请立即回中并确认停转')
        if not seen_motion:
            print('未观察到非零直行目标。')
        print('观测结束。只记录指令，不自动判定起转，不解除 Jetson 禁止。')
        return state

    def action(self, name, speed=None):
        if speed is not None and (not 4 <= ACTIONS.get(name, 0) <= 9 or type(speed) is not int or not 1 <= speed <= MAX_SPEED):
            raise ValueError('--speed 仅用于履带点动，范围 1 至 2500')
        self.amount = 200 if speed is None else speed
        deadline = self.clock() + 6.
        while not self.error and self.clock() - self.heartbeat_at >= 2.5 and self.clock() < deadline:
            if self.guard:
                self.guard.check()
            self.poll()
            sleep(.01)
        self._check(name not in ('board', 'stop'))
        if name == 'stop':
            return self.stop(verify=True)
        self.ticket = secrets.randbits(64) or 1
        first = self._exchange(QUERY)
        if name == 'board':
            return first
        if first.manual < 0 and name != 'probe':
            raise RuntimeError('检测到 USB1。1 秒点动、权限锁和转速回读需要 CH11-USB2 固件')
        if speed is not None and first.amount < 0:
            raise RuntimeError('--speed 需要 CH11-USB3，未发动作')
        if name != 'probe':
            first.check_idle()
        if name == 'enable':
            s = self._exchange(ENABLE, True)
            if s.manual != 0 or s.phase != IDLE or s.reason:
                raise RuntimeError('未允许申请。' + s.describe())
            return s
        if name == 'tracks':
            return self._inspect()
        if name == 'meter':
            return self._meter(first)
        if name != 'probe' and first.manual:
            raise RuntimeError('stop 已禁止 Jetson 动作。确认需要恢复申请后再执行 bash ch11.sh enable')
        print(first.describe(), flush=True)
        if 4 <= ACTIONS.get(name, 0) <= 9:
            print(f'本次速度幅值={self.amount}，限时 1 秒。', flush=True)
        confirm(name, self.guard)
        wait = self._after_confirmation()
        current = self._exchange(QUERY, True)
        if name == 'probe':
            print(f'确认后 {wait:.3f} 秒收到新 PX4 MAVLink 2 心跳，二次查询成功。未申请控制，未发动作。')
            return current
        current.check_idle()
        if current.manual != 0 or (current.amount >= 0) != (first.amount >= 0):
            raise RuntimeError('未确认 USB2 授权，未发送动作')
        if current.rc != first.rc:
            raise RuntimeError('确认期间控制状态改变。' + current.describe())
        if self.amount > 200:
            checked = self._inspect()
            if (checked.amount < 0 or checked.rc != first.rc or checked.manual != 0 or
                    any(w.mode != 1 or w.torque != 1 or w.goal != 0 or w.speed != 0 for w in checked.wheels)):
                raise RuntimeError('未确认两侧速度模式、使能及静止，未发动作。' + checked.feedback())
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
    parser.add_argument('action', choices=['board', 'rc', 'probe', 'tracks', 'meter', 'stop', 'enable', *ACTIONS])
    parser.add_argument('--speed', type=int)
    args = parser.parse_args()
    name = args.action
    if args.speed is not None and (not 4 <= ACTIONS.get(name, 0) <= 9 or not 1 <= args.speed <= MAX_SPEED):
        parser.error('--speed 仅用于履带点动，范围 1 至 2500')
    if name == 'rc':
        from .rc_check import main as diagnose, CH11RadioCheck
        return diagnose(CH11RadioCheck)
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupted)
    try:
        with CancelGuard(name) as guard:
            client = Client.open()
            try:
                guard.check_port(client.port.port)
                client.guard = guard
                state = client.action(name, args.speed)
                print(state.describe(), '飞控已解锁' if client.armed else '飞控未解锁')
                if name == 'enable':
                    print('允许 Jetson 申请单次动作。没有接管，没有发动作。')
                if name == 'stop':
                    if state.manual < 0:
                        print('USB1 只能结束当次操作，无法锁定权限或确认遥控接回。')
                    elif state.rc != 1:
                        print('Jetson 已禁止，未确认有效遥控输入。')
                    else:
                        print('Jetson 已禁止。原版循环已处理新的遥控帧。')
                if name in ACTIONS:
                    bits = 0x30 if name == 'fold' else 0x0F
                    print('舵机写应答齐全。' if state.acks & bits == bits else '舵机写应答不全，机构仍可能已动作。')
                if name == 'tracks' or name in ACTIONS and name != 'fold':
                    print(state.feedback())
                    if any(w.mode != 1 or w.torque != 1 for w in state.wheels):
                        print('未确认两侧速度模式和扭矩使能，暂停点动。')
                    elif name != 'tracks':
                        sides = {'left-track': (0,), 'right-track': (1,)}.get(name, (0, 1))
                        if any(state.wheels[i].peak in (-32768, 0) for i in sides):
                            print('未观察到预期侧转速，不能认定点动成功，请暂停测试。')
                if name in ACTIONS or name == 'stop':
                    print('回包不能证明机体移动或停转。未停立即独立断电。')
            finally:
                client.close()
    except (KeyboardInterrupt, EOFError, ImportError, OSError, RuntimeError, ValueError) as exc:
        if name in ('board', 'probe', 'tracks', 'meter'):
            sys.exit(f'CH11 {name} 未完成。{exc} 本次仅作只读检查。')
        sys.exit(f'CH11 {name} 未完成。{exc} 请核实实机，未停立即独立断电。')


if __name__ == '__main__':
    main()
