"""USB4 single forward measurement. Motion is never retried or chained."""
import argparse
from datetime import datetime
from pathlib import Path
import re
import signal
import sys
import time

from . import ch11, speed_cal


def idle(client, state):
    deadline = client.clock() + 2.6
    while state.phase in (ch11.DONE, ch11.ABORTED):
        if client.clock() >= deadline:
            raise RuntimeError('原版控制未恢复空闲')
        time.sleep(.07)
        state = client._exchange(ch11.QUERY, True)
    if state.run_ms < 0:
        raise RuntimeError('接口版本已改变')
    speed_cal.check_state(state, True)


def verify(state):
    if (state.phase != ch11.DONE or state.kind != ch11.FIXED or state.reason or
            state.amount != 1000 or state.manual != 1 or state.rc != 1 or
            not 3000 <= state.run_ms <= 3120 or state.acks & 15 != 15 or len(state.wheels) != 2):
        raise RuntimeError('未确认完整的 3 秒指令与两侧停车应答。' + state.describe())
    for w, sign in zip(state.wheels, (1, -1)):
        if ((w.mode, w.torque, w.goal) != (1, 1, sign * 1000) or
                w.peak == -32768 or w.peak * sign <= 0):
            raise RuntimeError('两侧方向、目标或转速峰值异常。' + state.feedback())


def measure(client):
    first = client.action('board')
    if first.run_ms < 0:
        raise RuntimeError('需要 CH11-USB4 固件，旧版仅查询，未发动作')
    client._check(True)
    first.check_idle()
    if first.rc != 1:
        raise RuntimeError('请确认有效遥控、地面档、低油门和回中')
    idle(client, client.stop(verify=True))
    print('标好车身起点。确认后会自动起步，无需推杆。Ctrl+C 尝试中止，未停立即独立断电。', flush=True)
    ch11.confirm('fixed', client.guard)
    client._after_confirmation()
    checked = speed_cal.inspect(client)
    if checked.run_ms < 0:
        raise RuntimeError('未确认 USB4 回读')
    # Keep the inspection ticket. A normal ch11 enable would unlock unrelated actions.
    client.amount = 1000
    try:
        grant = client._exchange(ch11.ENABLE, True, fixed_enable=True)
        speed_cal.check_state(grant, True)
        if grant.run_ms != 65535:
            raise RuntimeError('未取得单次标定许可')
        finished = client._perform(ch11.FIXED)
    finally:
        # This STOP has its own ticket and ignores a triggered local CancelGuard.
        stopped = client.stop(verify=True)
    verify(finished)
    print(f'飞控计时 {finished.run_ms} ms，已请求停车。核实实车已停止。', flush=True)
    idle(client, stopped)
    if speed_cal.inspect(client).run_ms < 0:
        raise RuntimeError('未确认 USB4 停车回读')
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
