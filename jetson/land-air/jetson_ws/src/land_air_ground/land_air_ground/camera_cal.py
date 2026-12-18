"""D435i ground calibration with the existing CH11-USB5 transaction."""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import re
import signal
import sys
from tempfile import NamedTemporaryFile
import time

from . import calibration, ch11, fixed_speed
from .camera_measure import CameraOrigin, Mount, estimate, position_sensitivity, require
from .camera_stream import live


SOURCE = 'd435i-openvins-usb5-v1'


class CameraClient(ch11.Client):
    """Guard the controlled exchanges, never block STOP or its acknowledgement."""
    feed = None

    def _check(self, disarmed):
        super()._check(disarmed)
        if disarmed and self.feed is not None and self.feed.active:
            self.feed.check()

    def _exchange(self, op, control=False, **options):
        if op == ch11.ENABLE:
            require(options.get('planned') in ch11.CAL.values(), '只允许单次标定')
            self.feed.begin()
        if op in ch11.CAL.values():
            require(self.feed.active, '未确认相机状态')
            self.feed.start = time.monotonic()
        return super()._exchange(op, control, **options)


def read_mount(root):
    path = root/'mount.json'
    require(path.is_file(), '请先用 mount 记录相机安装位置，详见 D435I-CAL.txt')
    return Mount(**json.loads(path.read_text(encoding='utf8')))


def config(root, args):
    mount = Mount(args.xyz_cm, args.rpy_deg, args.yaw_deg)
    root.mkdir(exist_ok=True, parents=True)
    with NamedTemporaryFile(mode='w', dir=root, encoding='utf8', delete=False) as f:
        json.dump(mount.settings(), f, allow_nan=False, indent=2)
    Path(f.name).replace(root/'mount.json')
    print('仅记录安装参数，单位 cm 和 °。', mount.settings())
    print('位置相对两履带接地中心，前、左、上为正。rpy_deg 为 None 时在水平地面自动测横滚和俯仰。')


def show(row):
    print(f"VIO 转角 {row['vio_deg']:+.2f}°，陀螺积分 {row['gyro_deg']:+.2f}°，"
          f"差 {row['disagreement_deg']:.2f}°。左正右负。")
    camera = 'camera_dx_cm' in row
    label, key = ('相机 camera_link', 'camera') if camera else ('车体中心', 'center')
    print(f"VIO 估计{label}前移 {row[key+'_dx_cm']:+.2f} cm，左移 {row[key+'_dy_cm']:+.2f} cm，"
          f"静止散布 {row['static_noise_cm']:.2f} cm。")
    if 'camera_excursion_cm' in row:
        print(f"相机最大偏移 {row['camera_excursion_cm']:.2f} cm。转向时相机可走弧线，仅测角，无法判断车体中心是否移动。")
    if 'run_ms' in row:
        rates = calibration.rates(row)
        if row['kind'] == 'forward':
            stop = '分辨不足，待测' if row['stop_cm'] is None else f"{row['stop_cm']:.2f} cm"
            print(f"等效速度 {rates['v_mps']:.4f} m/s，停车余移估计 {stop}。")
        else:
            print(f"等效角速度 {rates['omega_rad_s']:+.4f} rad/s。")


def hand(feed):
    input('只测不控。隔离驱动与旋翼动力，保持静止，按回车开始 > ')
    feed.begin()
    input('缓慢向左转动车体，保持水平，停稳后回车，继续静止两秒 > ')
    trace = feed.finish(time.monotonic(), 0.)
    row = estimate(**trace, mount=feed.mount, kind='hand')
    show(row)
    require(row['vio_deg'] > 3 and row['gyro_deg'] > 0, '没有测到明确左转，请核对安装与实物方向')
    print('左转符号一致。未连接飞控，未保存标定样本。')


def capture(feed, kind, speed):
    markers = []

    def zero(window):
        markers.append((time.monotonic(), window))

    with ch11.CancelGuard('calibrate') as guard:
        client = CameraClient.open()
        try:
            guard.check_port(client.port.port)
            client.guard, client.feed = guard, feed
            state = fixed_speed.measure(client, kind=kind, speed=speed, on_zero=zero)
        finally:
            client.close()
    require(len(markers) == 1, '未获得停车时标')
    print('保持车体和遥控静止，继续采集终点。', flush=True)
    trace = feed.finish(*markers[0])
    result = estimate(**trace, mount=feed.mount, kind=kind)
    return dict(schema=calibration.SCHEMA, source=SOURCE,
                id=datetime.now().strftime('%Y%m%d-%H%M%S-%f'), kind=kind, speed=speed,
                run_ms=state.run_ms, cue_window_ms=round(trace['window']*1000, 3),
                peak_raw=[w.peak for w in state.wheels], mount=feed.mount.settings(),
                trace=trace, **result)


def check_group(trials, mount=None):
    for r in trials:
        require(r.get('source') == SOURCE and 'trace' in r, '该组有非相机记录，请换组')
        expected = mount.settings() if mount is not None else trials[0]['mount']
        require(r['mount'] == expected, '安装参数已改变，使用 --session floor2 等新组名')


def replay(row, camera=False):
    mount = CameraOrigin() if camera or calibration.camera_origin(row) else Mount(**row['mount'])
    result = estimate(**row['trace'], mount=mount, kind=row['kind'])
    show({**row, **result, 'mount': mount.settings()})
    print('按原始时标重新计算，未改记录。停车余移仅显示相机测量值。')


def review(folder, trials, tape):
    """Compare stored forward trials in the camera's initial horizontal axes."""
    forward = [r for r in trials if r['kind'] == 'forward']
    if tape:
        require(any(r['id'] == tape[0] for r in forward), '卷尺编号必须对应本组已保存的直行记录')
        measured = calibration.value(tape[1], .001, 5000)
    if not forward:
        return False
    rows = []
    for row in forward:
        trace, ident = row['trace'], row['id']
        # Offline comparison only. Keep even off-axis displacements visible.
        result = estimate(**trace, mount=CameraOrigin(), kind='hand')
        x, y = result['camera_dx_cm'], result['camera_dy_cm']
        sec = row['run_ms']/1000
        data = dict(id=ident, speed=row['speed'], run_ms=row['run_ms'],
                    camera_x_cm=x, camera_y_cm=y, camera_xy_cm=math.hypot(x, y),
                    camera_v_mps=x/100/sec, yaw_deg=result['vio_deg'],
                    peak_yaw_deg=result['peak_yaw_deg'])
        print(f"{ident}  相机前移 {x:+.2f} cm，左移 {y:+.2f} cm，水平合位移 {data['camera_xy_cm']:.2f} cm，"
              f"最大航向变化 {result['peak_yaw_deg']:.2f}°")
        if not calibration.camera_origin(row):
            bound = position_sensitivity(trace['poses'], trace['imu'], trace['start'], row['resolved_rpy_deg'])
            data.update(body_x_cm=row['x_cm'], body_y_cm=row['y_cm'], xyz_bound_cm_per_cm=bound)
            print(f"  原车体估计前移 {row['x_cm']:+.2f} cm，左移 {row['y_cm']:+.2f} cm。"
                  f"固定安装角，若 XYZ 合误差 ≤ 5 cm，水平位移误差上界约 {5*bound:.3f} cm。")
        if tape and ident == tape[0]:
            data.update(tape_forward_cm=measured, tape_v_mps=measured/100/sec)
            print(f"  同趟卷尺前移 {measured:.2f} cm，等效速度 {data['tape_v_mps']:.4f} m/s。")
        rows.append(data)
    calibration.write_csv(folder/'camera-review.csv',
                          'id speed run_ms camera_x_cm camera_y_cm camera_xy_cm camera_v_mps yaw_deg '
                          'peak_yaw_deg body_x_cm body_y_cm xyz_bound_cm_per_cm tape_forward_cm tape_v_mps', rows)
    print('已写 camera-review.csv。仅对照，无自动纠偏。原组的汇总仍使用采集时的原点。')
    return True


def arguments(argv):
    parser = argparse.ArgumentParser(description='D435i 地面单趟标定。先阅读 D435I-CAL.txt。')
    subs = parser.add_subparsers(dest='op', required=True)
    def command(name):
        return subs.add_parser(name, allow_abbrev=False)
    p = command('mount')
    p.add_argument('--xyz-cm', type=float, nargs=3, required=True)
    g = p.add_mutually_exclusive_group()
    g.add_argument('--rpy-deg', type=float, nargs=3)
    g.add_argument('--yaw-deg', type=float, default=0.)
    for name in ('status', 'hand', *ch11.CAL, 'plan', 'report', 'pack', 'replay', 'brake'):
        p = command(name)
        if name != 'brake':
            p.add_argument('--camera', action='store_true', help='以 camera_link 为原点，无需量安装位置')
        if name not in ('status', 'hand'):
            p.add_argument('--session')
        if name in ch11.CAL:
            p.add_argument('speed', type=int, choices=ch11.AMOUNTS)
        if name in ('report', 'pack'):
            p.add_argument('--track-cm', type=float)
            p.add_argument('--tape', nargs=2, metavar=('ID', 'CM'))
        if name in ('replay', 'brake'):
            p.add_argument('id')
        if name == 'brake':
            p.add_argument('cm', type=float)
    args = parser.parse_args(argv)
    if hasattr(args, 'session') and args.session is None:
        args.session = 'camera1' if getattr(args, 'camera', False) else 'floor1'
    if getattr(args, 'tape', None) and not args.camera:
        parser.error('--tape 用于 --camera 离线对照')
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,39}', getattr(args, 'session', 'floor1')):
        parser.error('请使用字母或数字开头的简短组名')
    return args


def main(argv=None):
    args = arguments(argv)
    root = Path.home()/'land-air-camera'
    op = args.op
    if op == 'mount':
        return config(root, args)
    if op in ('status', 'hand'):
        with live(CameraOrigin() if args.camera else read_mount(root)) as feed:
            if op == 'hand':
                hand(feed)
            else:
                print('只读检查结束。未打开飞控串口。')
        return
    folder = root/args.session
    trials = calibration.load(folder)
    check_group(trials)
    if op == 'plan':
        if args.camera:
            check_group(trials, CameraOrigin())
        return calibration.show(calibration.summarize(trials))
    if op == 'replay':
        selected = [r for r in trials if r['id'] == args.id]
        require(len(selected) == 1, '请从 trials.csv 选择有效编号')
        return replay(selected[0], args.camera)
    if op == 'brake':
        calibration.add_stop(folder, args.id, args.cm)
        return calibration.report(folder)
    if op in ('report', 'pack'):
        if args.track_cm is not None:
            require(not args.camera, '相机原点不推算履带系数，请移除 --track-cm')
            calibration.value(args.track_cm, .1, 500)
        compared = args.camera and review(folder, trials, args.tape)
        return calibration.report(folder, args.track_cm, pack=(op == 'pack'), include_camera_review=compared)

    require(op in ch11.CAL and sys.stdin.isatty(), '实测需要现场交互终端')
    mount = CameraOrigin() if args.camera else read_mount(root)
    check_group(trials, mount)
    if args.camera:
        print('测量原点 camera_link，使用起始相机朝向。相机位移不代表车体中心位移。')
    folder.mkdir(exist_ok=True, parents=True)
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, ch11.interrupted)
    print('感知监测不覆盖盲区，必须清场并可独立急停。测试中及停车后两秒保持遥控回中。')
    with live(mount) as feed:
        row = capture(feed, op, args.speed)
    show(row)
    if input('核实停稳、方向正确，未架空、打滑或受干扰才保存。输入 y > ').strip().lower() != 'y':
        print('已弃用。')
        return
    check_group(calibration.load(folder), mount)
    calibration.save(folder, row)
    print('已保存', row['id'])
    calibration.report(folder)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, EOFError, RuntimeError, ImportError, KeyError, TypeError,
            KeyboardInterrupt) as exc:
        if sys.argv[1:2] == ['status']:
            sys.exit(f'只读检查未通过。{exc} 未打开飞控串口。')
        sys.exit(f'标定中止。{exc} 若有驱动，核实已停，未停立即独立断电。')
