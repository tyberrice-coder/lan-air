"""USB4/5 single timed measurement. Motion is never retried or chained."""
import argparse
from datetime import datetime
from pathlib import Path
import re
import signal
import sys
import time

from . import ch11, speed_cal


def idle(client, state, completed=None):
    deadline = client.clock() + 2.6
    while state.phase in (ch11.DONE, ch11.ABORTED):
        if completed and (state.phase == ch11.ABORTED or state.reason or state.rc != 1 or
                          state.manual != 1 or (state.route == 1 and (state.rc_left or state.rc_right))):
            raise RuntimeError('交回期间发生遥控干预或状态异常，本趟弃用')
        if client.clock() >= deadline:
            raise RuntimeError('原版控制未恢复空闲')
        time.sleep(.07)
        state = client._exchange(ch11.QUERY, True)
    if state.run_ms < 0:
        raise RuntimeError('接口版本已改变')
    speed_cal.check_state(state, True)


def parked(client, api):
    """Use a new INSPECT operation for each sample. Never accept a nonzero speed."""
    consecutive = 0
    for attempt in range(6):
        if attempt:
            time.sleep(.12)
        first = client.action('board')
        speed_cal.check_state(first, True)
        if first.api != api or first.run_ms < 0:
            raise RuntimeError('停稳检查时设备版本发生变化')
        s = client._inspect()
        speed_cal.check_state(s, True)
        if (s.api != api or s.run_ms < 0 or len(s.wheels) != 2 or
                any((w.mode, w.torque, w.goal) != (1, 1, 0) or abs(w.speed) > 50
                    for w in s.wheels)):
            raise RuntimeError('模式、扭矩、目标或速度异常，停止测试。' + s.feedback())
        if any(w.speed for w in s.wheels):
            consecutive = 0
            print('回读未静止，仅复查，不重发动作。' + s.feedback(), flush=True)
        else:
            consecutive += 1
            if consecutive == 2:
                print('连续两次新回读均为零。' + s.feedback(), flush=True)
                return s
    raise RuntimeError('未连续两次读到两侧目标与实速为 0，请核实停转')


SIGNS = {ch11.FIXED: (1, -1), ch11.CAL['forward']: (1, -1),
         ch11.CAL['left']: (-1, -1), ch11.CAL['right']: (1, 1)}
LABELS = {'forward': '直行', 'left': '原地左转', 'right': '原地右转'}


def verify(state, op=ch11.FIXED, speed=1000):
    if (state.phase != ch11.DONE or state.kind != op or state.reason or
            state.amount != speed or state.manual != 1 or state.rc != 1 or
            (op != ch11.FIXED and state.api != ch11.API5) or
            not 3000 <= state.run_ms <= 3120 or state.acks & 15 != 15 or len(state.wheels) != 2):
        raise RuntimeError('未确认完整的 3 秒指令与两侧停车应答。' + state.describe())
    for w, sign in zip(state.wheels, SIGNS[op]):
        if ((w.mode, w.torque, w.goal) != (1, 1, sign * speed) or
                w.peak == -32768 or w.peak * sign <= 0 or w.speed == -32768 or w.speed * sign <= 0):
            raise RuntimeError('两侧方向、目标或转速异常。' + state.feedback())


def measure(client, *, kind=None, speed=1000, on_zero=None):
    op = ch11.FIXED if kind is None else ch11.CAL[kind]
    if type(speed) is not int or speed not in ch11.AMOUNTS or (kind is None and speed != 1000):
        raise ValueError('幅值无效')
    first = client.action('board')
    if kind is not None and first.api != ch11.API5:
        raise RuntimeError('全套标定需要 CH11-USB5，旧版仅查询，未发动作')
    if first.run_ms < 0:
        raise RuntimeError('需要 CH11-USB4 或 USB5，旧版仅查询，未发动作')
    client._check(True)
    first.check_idle()
    if first.rc != 1:
        raise RuntimeError('请确认有效遥控、地面档、低油门和回中')
    idle(client, client.stop(verify=True))
    print('标好车身起点。确认后会自动起步，无需推杆。Ctrl+C 尝试中止，未停立即独立断电。', flush=True)
    if kind is None:
        ch11.confirm('fixed', client.guard)
    else:
        ch11.confirm('calibrate', client.guard, calibration=f'{LABELS[kind]}，幅值 {speed}')
    client._after_confirmation()
    parked(client, first.api)
    # Keep the last inspection ticket. A normal enable would unlock unrelated actions.
    client.amount = speed
    try:
        if kind is None:
            grant = client._exchange(ch11.ENABLE, True, fixed_enable=True)
        else:
            grant = client._exchange(ch11.ENABLE, True, planned=op)
        speed_cal.check_state(grant, True)
        if grant.run_ms != 65535 or grant.api != first.api:
            raise RuntimeError('未取得单次标定许可')
        finished = client._perform(op, on_zero=on_zero)
    finally:
        stopped = client.stop(verify=True)
    verify(finished, op, speed)
    print(f'飞控计时 {finished.run_ms} ms，已请求停车。核实实车已停止。', flush=True)
    idle(client, stopped, completed=finished)
    final = parked(client, first.api)
    if first.api == ch11.API5 and final.run_ms != finished.run_ms:
        raise RuntimeError('交回遥控后计时记录失效，可能有遥控干预，请弃用本趟')
    return finished


def record(folder, ident, finished):
    print('两侧目标和实速已读回 0，Jetson 普通动作已禁止。确认实车停稳、隔离驱动动力后再靠近。')
    print('架空、打滑、跑偏、未动或起止点不明，直接回车弃用。')
    while True:
        cm = input('用卷尺量车身同一标记的前进距离，单位 cm > ').strip()
        if not cm:
            print('本趟不纳入统计。')
            return
        try:
            result = speed_cal.metrics(1000, 1000, 3., 3., cm, 0., 'fixed3')
            break
        except ValueError as err:
            print(err)
    result.update(run_ms=finished.run_ms, peak_raw=[w.peak for w in finished.wheels])
    print(f"距离 {result['distance_cm']:g} cm，按 3 秒指令估算的等效速度 {result['speed_mps']:.4f} m/s，含起停影响。")
    if input('确认保存本趟？输入 y > ').strip().lower() == 'y':
        speed_cal.save(folder, ident, result)
        speed_cal.report(folder)
    else:
        print('未保存本趟。')


def main(argv=None):
    parser = argparse.ArgumentParser(description='USB4 单次直行 3 秒，固定幅值 1000', allow_abbrev=False)
    parser.add_argument('speed', choices=['1000'])
    parser.add_argument('--session', default='floor1')
    args = parser.parse_args(argv)
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,39}', args.session):
        parser.error('组名须以字母或数字开头，只支持字母、数字、下划线和短横线')
    if not sys.stdin.isatty():
        parser.error('需要交互终端现场确认')
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, ch11.interrupted)
    folder = Path.home()/'land-air-speed'/args.session
    folder.mkdir(parents=True, exist_ok=True)
    ident = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    with ch11.CancelGuard('fixed') as guard:
        client = ch11.Client.open()
        try:
            guard.check_port(client.port.port)
            client.guard = guard
            finished = measure(client)
        finally:
            client.close()
    record(folder, ident, finished)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, EOFError, RuntimeError, ImportError, KeyError, KeyboardInterrupt) as exc:
        sys.exit(f'标定中止。{exc} 核实实机停转，未停立即独立断电。')
