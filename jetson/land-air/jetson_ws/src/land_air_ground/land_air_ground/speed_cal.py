"""Tape-measure straight-line characterization. No propulsion or ownership messages."""
import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import re
from statistics import median
import sys
import time
from zipfile import ZIP_DEFLATED, ZipFile

from . import ch11

# Screening parameters for this experiment, not vehicle limits.
GAP = 0.25
MIN_STABLE = 1.20
TOLERANCE = 0.10
COLUMNS = ('id', 'method', 'target', 'median_raw', 'duration_s', 'distance_cm',
           'effective_s', 'speed_mps', 'counts_per_mps', 'stable_s')


def number(value, limit):
    x = float(value)
    if not math.isfinite(x) or not 0.001 <= x <= limit:
        raise ValueError(f'数据应至少为 0.001 且不超过 {limit}，请核对单位')
    return x


def target_value(value):
    x = int(value)
    if not 1 <= abs(x) <= 1000:
        raise ValueError('本实验参考档位的绝对值为 1 至 1000，负数只用于记录倒车')
    return x


def metrics(target, median_raw, seconds, effective, cm, stable, method):
    cm = number(cm, 5000)
    velocity = cm * 0.01 / effective
    return dict(method=method, target=target, median_raw=median_raw,
                duration_s=seconds, distance_cm=cm, effective_s=effective,
                speed_mps=math.copysign(velocity, target),
                counts_per_mps=abs(target) / velocity, stable_s=stable)


def timed(target, cm, seconds):
    seconds = number(seconds, 600)
    if seconds < 1:
        raise ValueError('过线时间不足 1 秒，暂停使用这条记录')
    return metrics(target, target, seconds, seconds, cm, seconds, 'timed')


def summarize_trace(rows, target):
    """Rows are fresh (PX4 response us, frame count, ID1 goal, ID2 goal) tuples."""
    if len(rows) < 3 or rows[0][2:] != (0, 0) or rows[-1][2:] != (0, 0):
        raise ValueError('缺少回中起止帧')
    for a, b in zip(rows, rows[1:]):
        if not 0 < b[0]-a[0] <= GAP*1e6 or not 0 < (b[1]-a[1]) % 65536 < 32768:
            raise ValueError('时间戳或遥控帧不连续')
    if any(left != -right or left*target < 0 or abs(left) > 5000 for _, _, left, right in rows):
        raise ValueError('本趟有转向、反向或无效目标')
    moving = [i for i, r in enumerate(rows) if r[2]]
    if not moving or moving[-1]-moving[0]+1 != len(moving):
        raise ValueError('需要一次连续直行，不能中途停车')
    start, end = moving[0], moving[-1]
    band = [i for i in moving if abs(rows[i][2] - target) <= abs(target)*TOLERANCE]
    if not band or band[-1]-band[0]+1 != len(band):
        raise ValueError('没有连续稳定的参考档位，或途中杆量变化过大')
    stable = (rows[band[-1]][0]-rows[band[0]][0])/1e6
    if stable < MIN_STABLE:
        raise ValueError('稳定指令段不足 1.2 秒')
    if (rows[band[0]][0]-rows[start][0] > 600000 or rows[end][0]-rows[band[-1]][0] > 600000
            or any(abs(rows[i][2]) > abs(target)*(1+TOLERANCE) for i in moving)):
        raise ValueError('起停过渡过长或超出参考档位，未纳入估算')
    # Assign each sampled command the interval between adjacent time midpoints.
    widths = [(rows[i+1][0]-rows[i-1][0])/2e6 for i in moving]
    effective = sum(dt*rows[i][2]/target for i, dt in zip(moving, widths))
    return dict(target=target, median_raw=median(rows[i][2] for i in band),
                seconds=sum(widths), effective=effective, stable=stable, method='tape')


class Observer(ch11.Client):
    """Keep USB3 read-only even if the parent class gains other operations."""
    def _exchange(self, op, control=False):
        if op not in (ch11.QUERY, ch11.INSPECT):
            raise RuntimeError('测速禁止接管或写入舵机')
        return super()._exchange(op, True)


def check_state(s, neutral=False):
    if s.amount < 0:
        raise RuntimeError('请核实 CH11-USB3 固件')
    if s.manual != 1:
        raise RuntimeError('请先运行 bash ch11.sh stop 并确认 Jetson禁止=1')
    if (s.phase != ch11.IDLE or s.owner or s.rc != 1 or s.route != 1 or
            s.reason not in (0, 5) or -32768 in (s.rc_left, s.rc_right)):
        raise RuntimeError('未确认原车地面档和有效遥控。' + s.describe())
    if neutral and (s.reason or s.rc_left or s.rc_right):
        raise RuntimeError('未确认遥控回中')


def inspect(client):
    s = client.action('board')
    check_state(s, True)
    s = client._inspect()
    check_state(s, True)
    print(s.feedback(), flush=True)
    if len(s.wheels) != 2 or any((w.mode, w.torque, w.goal, w.speed) != (1, 1, 0, 0)
                                 for w in s.wheels):
        raise RuntimeError('请保持回中。需要两侧模式=1、扭矩使能=1、目标和实速均为 0。检查先整车上电再插 USB')
    return s


def observe(client, target, rows, sleep=time.sleep):
    first = inspect(client)
    prior = first.frames
    start = fresh = first.stamp
    started = stopped = display = 0
    while True:
        sleep(.045)
        s = client._exchange(ch11.QUERY, True)
        check_state(s)
        if not 0 < s.stamp-fresh <= GAP*1e6:
            raise RuntimeError('遥控帧停更或通信间隔过长')
        if s.stamp-start > 60000000:
            raise RuntimeError('已到记录时限')
        if s.frames == prior:
            continue
        if (s.frames-prior) % 65536 >= 32768:
            raise RuntimeError('遥控帧计数回退')
        prior, fresh = s.frames, s.stamp
        left, right = s.rc_left, s.rc_right
        rows.append((fresh, prior, left, right))
        if len(rows) == 1:
            check_state(s, True)
            print(f'开始记录。参考 {target:+d}，仅遥控直行一次，优先看路，随时回中。软件不能停车。', flush=True)
        if left != -right or left*target < 0:
            raise RuntimeError('观察到转向或反向')
        if left:
            if stopped:
                raise RuntimeError('观察到再次起步')
            started = started or fresh
            if fresh-display > 250000:
                display = fresh
                print(f'{(fresh-started)/1e6:.2f}s  ID1={left:+d} ID2={right:+d}', flush=True)
        elif started:
            stopped = stopped or fresh
            if fresh-stopped >= 700000:
                break
    inspect(client)
    print('记录结束。先核实已停稳并隔离驱动动力。', flush=True)
    return summarize_trace(rows, target)


def capture(target, raw_file):
    print('仅遥控驾驶。记录器无停车能力。先在台架确认方向、遥控停车和独立断电有效。')
    print('拆桨、隔离旋翼动力、保持未解锁。机臂已到位，地面平整、路线清空，线缆固定不拖地。')
    print('用车身固定标记对准起点。保持回中，等待检查通过后的记录提示。')
    if not sys.stdin.isatty() or input('现场条件确认后输入 READY > ').strip() != 'READY':
        raise RuntimeError('取消本次记录')
    rows = []
    try:
        with ch11.CancelGuard('speed') as guard:
            client = Observer.open()
            try:
                guard.check_port(client.port.port)
                client.guard = guard
                return observe(client, target, rows)
            finally:
                client.close()
    except BaseException:
        print('立即遥控回中，核实停稳。异常时独立切断驱动动力。', file=sys.stderr)
        raise
    finally:
        if rows:
            write_csv(raw_file, ('px4_us', 'rc_frame', 'id1_goal', 'id2_goal'), rows)
            print(f'原始采样 {raw_file}')


def write_csv(path, header, rows):
    with path.open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)


def fit_tape(trials):
    """Distance = slope * command-equivalent time + repeatable start/stop offset."""
    if trials[0]['method'] != 'tape':
        return '', '', '', ''
    if len(trials) < 3:
        return '', '', '', '至少三趟'
    t = [r['effective_s'] for r in trials]
    d = [r['distance_cm'] for r in trials]
    raw = [r['median_raw'] for r in trials]
    if max(raw)-min(raw) > .10*abs(trials[0]['target']):
        return '', '', '', '各趟杆量差异偏大'
    span = max(t)-min(t)
    if span < 1 or not any(min(t)+.2*span <= x <= max(t)-.2*span for x in t):
        return '', '', '', '需短中长三种时长，跨度至少 1 秒'
    tm, dm = sum(t)/len(t), sum(d)/len(d)
    slope = sum((x-tm)*(y-dm) for x,y in zip(t,d)) / sum((x-tm)**2 for x in t)
    offset = dm-slope*tm
    residual = max(abs(y-(slope*x+offset)) for x,y in zip(t,d))
    if slope <= 0 or residual > max(1., .10*(max(d)-min(d))):
        return '', '', residual, '距离和时长不一致，请复测'
    return math.copysign(slope*.01, trials[0]['target']), offset, residual, '仅作直行对照'


def groups(records):
    grouped = {}
    for r in records:
        grouped.setdefault((r['method'], r['target']), []).append(r)
    for (method, target), trials in sorted(grouped.items()):
        speeds = [abs(r['speed_mps']) for r in trials]
        mid = median(speeds)
        spread = (max(speeds)-min(speeds))/mid
        status = ('不足三趟' if len(trials) < 3 else
                  '离散偏大，复测' if spread > .15 else
                  '过线实测' if method == 'timed' else '整段估算')
        yield (method, target, len(trials), median(r['median_raw'] for r in trials),
               math.copysign(mid, target), min(speeds), max(speeds),
               100*spread, abs(target)/mid, *fit_tape(trials), status)


def report(folder):
    trials = []
    for file in sorted(folder.glob('trial-*.json')):
        r = json.loads(file.read_text(encoding='utf-8'))
        if r['method'] not in ('tape', 'timed', 'fixed3') or r['id'] != file.stem[6:]:
            raise ValueError(f'记录无法识别 {file}')
        trials.append(r)
    if not trials:
        print('暂无已确认的测量记录。')
        return trials
    write_csv(folder/'trials.csv', COLUMNS, ([r[k] for k in COLUMNS] for r in trials))
    result = list(groups(trials))
    write_csv(folder/'summary.csv',
              ('method','target','trials','median_raw','median_mps','min_abs_mps','max_abs_mps',
               'range_pct','body_counts_per_mps','fit_mps','offset_cm','max_error_cm',
               'fit_note','quality'), result)
    for method, target, count, raw, v, low, high, spread, gain, fit, offset, error, note, status in result:
        label = {'tape': '卷尺整段估算', 'fixed3': '定值 3 秒等效', 'timed': '匀速过线'}[method]
        source = '指令幅值' if method == 'fixed3' else '杆量中位'
        print(f'{label}  参考档 {target:+d}  {count} 趟  {source} {raw:+.1f}  '
              f'速度中位 {v:+.4f} m/s  绝对值范围 {low:.4f}~{high:.4f}  '
              f'极差/中位 {spread:.1f}%  整车系数 {gain:.1f}  {status}')
        if fit != '':
            print(f'  长短趟拟合 {fit:+.4f} m/s  起停偏移 {offset:+.2f} cm  '
                  f'最大残差 {error:.2f} cm  {note}')
        elif note:
            print('  暂无拟合结果。' + note)
    print('结果仅供整车直行对照，未修改左右履带增益、标定开关或飞控参数。')
    print(folder/'summary.csv')
    return trials


def save(folder, ident, result):
    with (folder/f'trial-{ident}.json').open('x', encoding='utf-8') as f:
        json.dump(dict(id=ident, **result), f, indent=2, allow_nan=False)


def pack(folder, trials):
    if not trials:
        raise ValueError('没有可导出的有效数据')
    dest = folder.parent / f'{folder.name}-review.zip'
    files = [folder/'summary.csv', folder/'trials.csv']
    for r in trials:
        files.append(folder/f"trial-{r['id']}.json")
        if r['method'] == 'tape':
            files.append(folder/f"trace-{r['id']}.csv")
    if any(f.is_symlink() or not f.is_file() for f in files):
        raise ValueError('存在缺失记录或链接，未打包')
    with ZipFile(dest, 'w', ZIP_DEFLATED) as z:
        for f in files:
            z.write(f, f.name)
    print(f'仅在本机打包 {dest}')


def main(argv=None):
    parser = argparse.ArgumentParser(description='USB3 直线地速标定，只记录，不控制')
    commands = parser.add_subparsers(dest='op', required=True)
    for op in ('run', 'timed', 'report', 'pack'):
        p = commands.add_parser(op)
        p.add_argument('--session', default='floor1', help='同一地面、负载、电量条件的组名')
        if op == 'run':
            p.add_argument('target', type=target_value, nargs='?', default=1000)
        elif op == 'timed':
            p.add_argument('target', type=target_value)
            p.add_argument('cm', type=float)
            p.add_argument('seconds', type=float)
    a = parser.parse_args(argv)
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,39}', a.session):
        parser.error('分组名请用字母、数字、下划线或短横线，以字母或数字开头')
    folder = Path.home()/'land-air-speed'/a.session
    folder.mkdir(parents=True, exist_ok=True)
    if a.op in ('report','pack'):
        trials = report(folder)
        if a.op == 'pack':
            pack(folder, trials)
        return
    ident = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    if a.op == 'run':
        stats = capture(a.target, folder/f'trace-{ident}.csv')
        print(f"指令时长 {stats['seconds']:.3f} s  稳定段 {stats['stable']:.3f} s  "
              f"杆量中位 {stats['median_raw']:+.1f}  等效时长 {stats['effective']:.3f} s")
        print('跑偏、打滑、未动或无法确认起止点，请回车弃用。确认隔离动力后再接近车辆。')
        while True:
            cm = input('同一标记沿前进方向的起停位移，填正数，单位 cm > ').strip()
            if not cm:
                print('本趟不纳入统计。')
                return
            try:
                result = metrics(cm=cm, **stats)
                break
            except ValueError:
                print('请用厘米填写大于 0 的数字，或直接回车弃用。')
        print(f"位移 {result['distance_cm']:g} cm  参考档等效地速估算 {result['speed_mps']:+.4f} m/s")
    else:
        result = timed(a.target, a.cm, a.seconds)
        print(f"独立过线记录  杆量 {a.target:+d}  {a.cm:g} cm / {a.seconds:g} s  "
              f"速度 {result['speed_mps']:+.4f} m/s")
    if input('确认保存本趟？输入 y > ').strip().lower() != 'y':
        print('未保存本趟。')
        return
    save(folder, ident, result)
    report(folder)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, EOFError, RuntimeError, ImportError, KeyError, KeyboardInterrupt) as exc:
        sys.exit(f'测速中止。{exc} 记录器不能停车。')
