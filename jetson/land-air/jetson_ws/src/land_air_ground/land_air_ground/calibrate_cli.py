"""One attended three-second USB5 calibration trial or an offline analysis command."""
import argparse
from datetime import datetime
from pathlib import Path
import re
import signal
import sys

from . import calibration as cal, ch11, fixed_speed


class Discard(Exception):
    pass


def read(label, field, convert, optional=False):
    while True:
        raw = input(f'{label}  {field} > ').strip()
        if not raw:
            if optional:
                return None
            raise Discard
        try:
            return convert(raw)
        except ValueError as exc:
            print('请核对输入。', exc)


def collect(row):
    print('实车停稳并隔离驱动动力后再接近。架空、打滑、方向错误、无法确认起点时直接回车弃用。')
    kind = row['kind']
    if kind == 'forward':
        row['x_cm'] = read('车身中心向前位移，厘米', 'x_cm', lambda x: cal.value(x, .001, 5000))
        row['y_cm'] = read('中心横向位移，左正右负，厘米', 'y_cm', lambda y: cal.value(y, -5000, 5000))
        row['yaw_deg'] = read('车头偏角，左正右负，度。也可填前标记减后标记的 dx,dy',
                              'yaw_deg', lambda a: cal.heading(a, kind))
        row['stop_cm'] = read('从录像 STOP 提示到停稳的前向余移，厘米。无法判读请回车留空',
                              'stop_cm', lambda x: cal.value(x, 0, row['x_cm']), optional=True)
    else:
        row['angle_deg'] = read('确认实际' + cal.LABEL[kind] + '，累计转角填正数，度。小于 180 度也可填 dx,dy',
                                'angle_deg', lambda a: cal.heading(a, kind))
    result = cal.rates(row)
    if kind == 'forward':
        print(f"等效前进速度 {result['v_mps']:.4f} m/s，横偏 {row['y_cm']:+.2f} cm，"
              f"车头偏角 {row['yaw_deg']:+.2f}°，停车余移 {row['stop_cm'] if row['stop_cm'] is not None else '未测'} cm")
    else:
        print(f"等效角速度 {result['omega_rad_s']:+.4f} rad/s")
    if input('确认本趟测量有效并保存？输入 y > ').strip().lower() != 'y':
        raise Discard


def run_trial(kind, speed):
    cues = []

    def mark_zero(window):
        cues.append(window*1000)
        print('\n*** STOP *** 飞控已开始发零速，核实停转，未停立即独立断电。', flush=True)

    print('本次', cal.LABEL[kind], speed, '，无自动避障。录像时让终端、地面刻度与车身中心标记同框。')
    with ch11.CancelGuard('calibrate') as guard:
        client = ch11.Client.open()
        try:
            guard.check_port(client.port.port)
            client.guard = guard
            finished = fixed_speed.measure(client, kind=kind, speed=speed, on_zero=mark_zero)
        finally:
            client.close()
    if len(cues) != 1:
        raise RuntimeError('未取得飞控停车时标')
    print('两侧静止已复查。普通 Jetson 动作已禁止，遥控仍可控制。')
    return dict(schema=cal.SCHEMA, id=datetime.now().strftime('%Y%m%d-%H%M%S-%f'),
                kind=kind, speed=speed, run_ms=finished.run_ms,
                cue_window_ms=round(cues[0], 3), peak_raw=[w.peak for w in finished.wheels])


def main(argv=None):
    parser = argparse.ArgumentParser(description='CH11-USB5 单趟地面标定', allow_abbrev=False)
    cmds = parser.add_subparsers(dest='kind', required=True)
    for name in (*ch11.CAL, 'plan', 'report', 'pack', 'brake'):
        p = cmds.add_parser(name, allow_abbrev=False)
        p.add_argument('--session', default='floor1')
        if name in ch11.CAL:
            p.add_argument('speed', choices=[str(s) for s in ch11.AMOUNTS])
            p.add_argument('--bench', action='store_true', help='有实际动作，架空验方向和停车，不录数据')
        elif name == 'brake':
            p.add_argument('id')
            p.add_argument('cm', type=float)
        elif name in ('report', 'pack'):
            p.add_argument('--track-cm', type=float, help='实际左右履带中心距，厘米，仅做理想模型估算')
    args = parser.parse_args(argv)
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,39}', args.session):
        parser.error('组名请使用字母、数字、下划线和短横线，以字母或数字开头')
    folder = Path.home()/'land-air-cal'/args.session
    folder.mkdir(parents=True, exist_ok=True)
    if args.kind in ('report', 'pack'):
        width = args.track_cm
        if width is not None:
            width = cal.value(width, .1, 500)
        return cal.report(folder, width, args.kind == 'pack')
    if args.kind == 'plan':
        print('离线进度。每档每方向至少三趟，直行同步记录偏航和停车余移。')
        cal.show(cal.summarize(cal.load(folder)))
        return
    if args.kind == 'brake':
        cal.add_stop(folder, args.id, args.cm)
        return cal.report(folder)
    if not sys.stdin.isatty():
        parser.error('需要交互终端现场确认')
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, ch11.interrupted)
    cal.load(folder)  # Detect malformed records before requesting any movement.
    row = run_trial(args.kind, int(args.speed))
    if args.bench:
        print('台架结束，未纳入地面测量。')
        return
    try:
        collect(row)
    except Discard:
        print('已弃用。')
        return
    cal.save(folder, row)
    print('已保存编号', row['id'])
    cal.report(folder)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, EOFError, RuntimeError, ImportError, KeyError, TypeError, KeyboardInterrupt) as exc:
        sys.exit(f'标定未完成。{exc} 如连接实机，请核实停转，未停立即独立断电。')
