"""One bounded, operator-confirmed JOG4 track motion. No camera or ROS."""
import argparse
import secrets
import signal
import sys

from . import bench, ground_usb as g

# Raw velocity counts, not calibrated m/s. ID2 has reversed mounting.
VECTORS = {
    'left-track': (200, 0), 'right-track': (0, -200),
    'forward': (200, -200), 'back': (-200, 200),
    'left': (-200, -200), 'right': (200, 200),
}
PULSE = .300
PERIOD = .040


class JogStatus(g.Status):
    def describe(self):
        text = super().describe('JOG4')
        return text + ('，检查速度反馈、方向或机械卡滞' if self.reason == 26 else '')


class JogLink(g.GroundLink):
    label = 'JOG4'
    wire_command, wire_report, wire_magic = 0xCA83, 0xCA84, b'LGJ4'
    status_type = JogStatus
    diagnostics = '，本命令需要 CH11-JOG4 固件，GROUND4 与原版 CH11 均不支持'


def check_state(link, state, epoch, lease=None):
    link.check(state)
    if (state.mode != g.JETSON or state.epoch != epoch or not state.flags & g.FOLDED
            or abs(state.pos3-1141) > 35 or abs(state.pos4-2959) > 35):
        raise RuntimeError('需要 JETSON 模式且机臂折叠到位。' + state.describe())
    if lease is None:
        if not state.stopped() or state.flags & g.LEASE:
            raise RuntimeError('等待履带停稳并释放控制。' + state.describe())
    elif not state.flags & g.LEASE or (state.session, state.seq) != lease:
        raise RuntimeError('控制会话失效。' + state.describe())


def measure(state, pair, peaks):
    if not state.flags & g.MOVING or state.flags & g.STILL:
        raise RuntimeError('未确认点动输出。' + state.describe())
    for i, speed in enumerate((state.speed1, state.speed2)):
        if not speed:
            continue  # First ACK can still describe the previous wheel sample.
        if abs(speed) > 450 or speed*pair[i] <= 0:
            raise RuntimeError(f'ID{i+1} 无有效反馈、方向异常或超速。' + state.describe())
        if abs(speed) > abs(peaks[i]):
            peaks[i] = speed


def jog(link, action):
    """Return only after a matched RELEASE and consecutive stationary samples."""
    pair = VECTORS[action]
    initial = link.status()
    epoch = initial.epoch
    check_state(link, initial, epoch)
    print(initial.describe(), flush=True)
    g.confirm('JOG', f'单次 {action}，ID1/ID2 指令 {pair}，约 0.30 秒。确认周围无人、无障碍。')
    current = link.status()
    check_state(link, current, epoch)
    session, seq = secrets.randbits(64) or 1, 1
    peaks = [0, 0]
    try:
        last = link.received_at
        ack = link.exchange(current, g.CLAIM, session, seq)
        check_state(link, ack, epoch, (session, seq))
        if not ack.stopped():
            raise RuntimeError('零速握手未确认')
        deadline = None
        while True:
            # Fetch a new board challenge. Neither query nor a previous ACK
            # extends the last command's 150 ms lifetime.
            s = link.sample(last + .125)
            check_state(link, s, epoch, (session, seq))
            now = link.clock()
            if now >= last + .125:
                raise RuntimeError('点动通信超时')
            if deadline is not None:
                measure(s, pair, peaks)
                if now >= deadline:
                    break
            else:
                if not s.stopped():
                    raise RuntimeError('首条速度指令前履带出现运动')
                deadline = now + PULSE
            last = link.received_at
            seq += 1
            ack = link.exchange(s, g.DRIVE, session, seq, *pair)
            check_state(link, ack, epoch, (session, seq))
            measure(ack, pair, peaks)
            bench.sleep(max(0., min(deadline, now + PERIOD) - link.clock()))

        ack = link.exchange(s, g.RELEASE, session, seq+1)
        parked = None

        def settled(state):
            nonlocal parked
            if state.flags & g.LEASE or state.flags & g.MOVING or not state.flags & g.FOLDED:
                raise RuntimeError('释放后控制权或姿态异常。' + state.describe())
            if not state.stopped():
                parked = None
                return False
            if parked is None:
                parked = state.stamp
            return state.stamp - parked >= 100000

        final = link.wait_state(ack, g.JETSON, settled, .7, (0,))
        check_state(link, final, epoch)
        if any(expected and not peak for expected, peak in zip(pair, peaks)):
            raise RuntimeError(f'未检测到所需履带速度反馈，采样峰值 {peaks}')
    except BaseException:
        # Includes Ctrl+C and termination, even if the claim ACK was lost.
        link.abort()
        raise
    print(f'{action} 点动结束。速度反馈采样峰值 ID1={peaks[0]} ID2={peaks[1]}')
    return final


def interrupted(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('action', choices=['board', 'stop', *g.ACTIONS, *VECTORS])
    action = parser.parse_args().action
    if action == 'stop':
        action = 'halt'
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupted)
    try:
        link = JogLink.open()
        try:
            state = jog(link, action) if action in VECTORS else link.action(action)
            print(state.describe())
        finally:
            link.close()
    except (KeyboardInterrupt, EOFError, ImportError, OSError, ValueError, RuntimeError) as exc:
        sys.exit(f'JOG4 {action} 未完成。{exc} 请现场核实停转，未停立即独立断电。')


if __name__ == '__main__':
    main()
