"""Offline reductions of independent, fixed-duration trials in a single floor session."""
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
import re
from statistics import median
from tempfile import NamedTemporaryFile
from zipfile import ZIP_DEFLATED, ZipFile

from .ch11 import AMOUNTS, CAL

LABEL = {'forward': '直行', 'left': '左转', 'right': '右转'}
REPEATS = 3
MAX_SPREAD = .15
ID = re.compile(r'[0-9]{8}-[0-9]{6}-[0-9]{6}')
SCHEMA = 'ch11-usb5-v1'
CAMERA_FRAME = 'camera_link'


def camera_origin(r):
    mount = r.get('mount')
    return isinstance(mount, dict) and mount.get('origin') == CAMERA_FRAME


def arc_consistent(r):
    # For an ideal circular arc, the chord points halfway through the turn.
    bearing = math.degrees(math.atan2(r['y_cm'], r['x_cm']))
    return abs(bearing - r['yaw_deg']/2) <= 5


def value(raw, low, high):
    if isinstance(raw, bool) or not isinstance(raw, (str, int, float)):
        raise ValueError('数值类型错误')
    x = float(raw)
    if not math.isfinite(x) or not low <= x <= high:
        raise ValueError(f'数值超出记录范围 {low:g} 至 {high:g}')
    return x


def heading(raw, kind):
    """Accept an observed angle or final front minus rear vector, initial nose at +x."""
    parts = raw.replace('，', ',').split(',')
    if len(parts) == 1:
        return value(raw, -89, 89) if kind == 'forward' else value(raw, .001, 3600)
    if len(parts) != 2:
        raise ValueError('请输入角度，或前标记减后标记的 dx,dy')
    x, y = (value(t, -500, 500) for t in parts)
    if math.hypot(x, y) < 1:
        raise ValueError('两个车身标记过近，请核对厘米数')
    deg = math.degrees(math.atan2(y, x))
    if kind == 'forward':
        return value(deg, -89, 89)
    if abs(deg) >= 179.999 or deg * (1 if kind == 'left' else -1) <= 0:
        raise ValueError('终向与预期不符或转角有歧义，请核实方向和累计转角')
    return abs(deg)


def validate(r):
    if (r['schema'] != SCHEMA or not ID.fullmatch(r['id']) or r['kind'] not in CAL
            or type(r['speed']) is not int or r['speed'] not in AMOUNTS
            or type(r['run_ms']) is not int or not 3000 <= r['run_ms'] <= 3120):
        raise ValueError('记录的版本、编号、方向、幅值或计时错误')
    value(r['cue_window_ms'], 0, 1000)
    if r['kind'] == 'forward':
        x = value(r['x_cm'], .001, 5000)
        value(r['y_cm'], -5000, 5000)
        value(r['yaw_deg'], -89, 89)
        if r['stop_cm'] is not None:
            value(r['stop_cm'], 0, x)
    else:
        value(r['angle_deg'], .001, 3600)
    return r


def save(folder, r):
    validate(r)
    with (folder/f"trial-{r['id']}.json").open('x', encoding='utf8') as f:
        json.dump(r, f, ensure_ascii=False, allow_nan=False, indent=2)


def load(folder):
    trials = []
    for file in sorted(folder.glob('trial-*.json')):
        if not file.is_file() or file.is_symlink():
            raise ValueError(f'无效的记录文件 {file}')
        r = validate(json.loads(file.read_text(encoding='utf8')))
        if file.stem != 'trial-' + r['id']:
            raise ValueError(f'记录编号不匹配 {file}')
        extra = folder/f"brake-{r['id']}.json"
        if extra.exists():
            if extra.is_symlink() or r['kind'] != 'forward' or r['stop_cm'] is not None:
                raise ValueError(f'补录冲突 {extra}')
            data = json.loads(extra.read_text(encoding='utf8'))
            if data['id'] != r['id']:
                raise ValueError('补录编号错误')
            r['stop_cm'] = value(data['stop_cm'], 0, r['x_cm'])
        trials.append(r)
    return trials


def add_stop(folder, ident, cm):
    row = next((r for r in load(folder) if r['id'] == ident), None)
    if row is None or row['kind'] != 'forward' or row['stop_cm'] is not None:
        raise ValueError('编号不存在、不是直行记录或已有停车数据')
    cm = value(cm, 0, row['x_cm'])
    with (folder/f'brake-{ident}.json').open('x', encoding='utf8') as f:
        json.dump(dict(id=ident, stop_cm=cm), f, allow_nan=False)


def rates(r, width_cm=None):
    """Use measured board time. Ground displacement includes startup and coasting."""
    sec = r['run_ms'] / 1000
    if r['kind'] != 'forward':
        angle = r['angle_deg'] * (1 if r['kind'] == 'left' else -1)
        return dict(omega_rad_s=math.radians(angle)/sec)
    x, y, a = r['x_cm'], r['y_cm'], math.radians(r['yaw_deg'])
    result = dict(v_mps=x/100/sec, lateral_cm_per_m=100*y/x, yaw_deg_per_m=100*r['yaw_deg']/x)
    if camera_origin(r):
        return result  # Camera translation cannot identify individual track gains.
    result.update(bias_rad_s=a/sec, correction_rad_s=-a/sec)
    if width_cm is not None:
        # Differential-drive approximation only. Slipping tracks can violate this model.
        width = value(width_cm, .1, 500)
        chord = math.hypot(x, y)
        arc = chord if abs(a) < 1e-7 else chord*a/(2*math.sin(a/2))
        left, right = arc - width*a/2, arc + width*a/2
        if min(left, right) > 0 and arc_consistent(r):
            result.update(model_k_left=r['speed']*100*sec/left,
                          model_k_right=r['speed']*100*sec/right)
    return result


def summarize(trials, width_cm=None):
    trials = list(trials)
    origins = {camera_origin(r) for r in trials}
    if len(origins) > 1:
        raise ValueError('相机原点和车体中心记录不能混合汇总')
    camera = True in origins
    if camera and width_cm is not None:
        raise ValueError('相机原点不支持 --track-cm 或履带增益推算')
    groups = defaultdict(list)
    for r in trials:
        validate(r)
        groups[r['kind'], r['speed']].append(r)
    rows = []
    for kind in CAL:
        turning = kind != 'forward'
        axis = 'omega_rad_s' if turning else 'v_mps'
        prior = None
        for speed in AMOUNTS:
            group = groups[kind, speed]
            n = len(group)
            row = dict(kind=kind, speed=speed, n=n, stop_n=None, repeat_ok=False,
                       increasing=None, status='待测')
            if camera:
                row['origin'] = CAMERA_FRAME
            rows.append(row)
            if not turning:
                row['stop_n'] = 0
            if not group:
                continue
            results = [rates(r, width_cm) for r in group]
            vals = [abs(d[axis]) for d in results]
            mid = median(vals)
            spread = (max(vals) - min(vals))/mid
            row.update(min_abs=min(vals), max_abs=max(vals), spread_pct=100*spread,
                       repeat_ok=n >= REPEATS and spread <= MAX_SPREAD,
                       increasing=None if prior is None else mid > prior)
            prior = mid
            for key in results[0]:
                if all(key in d for d in results):
                    row[key] = median(d[key] for d in results)
            notes = []
            if n < REPEATS:
                notes.append('不足三趟')
            if spread > MAX_SPREAD:
                notes.append('重复性待复核')
            if row['increasing'] is False:
                notes.append('档位非递增')
            if not turning:
                stops = [r['stop_cm'] for r in group if r['stop_cm'] is not None]
                row.update(stop_n=len(stops), stop_max_cm=max(stops, default=None),
                           stop_median_cm=median(stops) if stops else None,
                           max_abs_yaw_deg=max(abs(r['yaw_deg']) for r in group),
                           max_abs_y_cm=max(abs(r['y_cm']) for r in group))
                if len(stops) < REPEATS:
                    notes.append('停车数据不足')
                if width_cm is not None and 'model_k_left' not in row:
                    notes.append('轨迹不符合理想圆弧')
                if any('trace' in r and not arc_consistent(r) for r in group):
                    notes.append('位移方向与理想圆弧不符，勿据此修正履带')
            row['status'] = '、'.join(notes) if notes else '已采样'
    return rows


def write_csv(path, fields, rows):
    with NamedTemporaryFile(mode='w', dir=path.parent, encoding='utf-8-sig', newline='', delete=False) as f:
        writer = csv.DictWriter(f, fieldnames=fields.split(), extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)
    Path(f.name).replace(path)


def show(rows):
    if rows and rows[0].get('origin') == CAMERA_FRAME:
        print('相机原点 camera_link。横偏和余移仅表示相机估计，转向仅测角，不判断车辆是否绕中心转动。')
    for r in rows:
        text = f"{LABEL[r['kind']]} {r['speed']}  {r['n']} 趟"
        if r['n'] and r['kind'] == 'forward':
            stop = '待测' if not r['stop_n'] else f"{r['stop_max_cm']:.2f} cm"
            text += (f"  {r['v_mps']:.4f} m/s  横偏 {r['lateral_cm_per_m']:+.2f} cm/m"
                     f"  偏航 {r['yaw_deg_per_m']:+.2f} °/m  停车观测最大 {stop}（{r['stop_n']} 趟）")
        elif r['n']:
            text += f"  {r['omega_rad_s']:+.4f} rad/s"
        print(text + '  ' + r['status'])
    print('各档按 3 秒指令的起停位移和飞控实际计时估算。停车观测存在时标延迟，不能用作安全距离。')


def report(folder, width_cm=None, pack=False, include_camera_review=False):
    trials = load(folder)
    rows = summarize(trials, width_cm)
    show(rows)
    missing = [r['id'] for r in trials if r['kind'] == 'forward' and r['stop_cm'] is None]
    if missing:
        print('未录入停车距离的编号', ' '.join(missing))
    if not trials:
        if pack:
            raise ValueError('没有实测记录，未打包')
        return
    camera = camera_origin(trials[0])
    suffix = ' origin' if camera else ''
    write_csv(folder/'trials.csv',
              'id kind speed run_ms cue_window_ms x_cm y_cm yaw_deg stop_cm angle_deg '
              'v_mps omega_rad_s lateral_cm_per_m yaw_deg_per_m bias_rad_s correction_rad_s '
              'model_k_left model_k_right' + suffix,
              (dict(r, origin=CAMERA_FRAME if camera else '', **rates(r, width_cm)) for r in trials))
    write_csv(folder/'summary.csv',
              'kind speed n v_mps omega_rad_s min_abs max_abs spread_pct lateral_cm_per_m yaw_deg_per_m '
              'bias_rad_s correction_rad_s max_abs_y_cm max_abs_yaw_deg stop_n stop_median_cm stop_max_cm '
              'model_k_left model_k_right repeat_ok increasing status' + suffix, rows)
    output = dict(schema=SCHEMA, session=folder.name, track_center_spacing_cm=width_cm,
                  calibrated=False, unit='m/s, rad/s, cm', motion_seconds=3,
                  sample_sets_complete=all(r['n'] >= REPEATS and
                                           (r['stop_n'] is None or r['stop_n'] >= REPEATS) for r in rows),
                  observations=rows)
    if camera:
        output['origin'] = CAMERA_FRAME
    with NamedTemporaryFile(mode='w', dir=folder, encoding='utf8', delete=False) as f:
        json.dump(output, f, allow_nan=False, ensure_ascii=False, indent=2)
    Path(f.name).replace(folder/'calibration.json')
    print('汇总文件', folder/'summary.csv')
    print('仅导出测量结果。未改飞控、规划器、左右增益或 calibrated。')
    if pack:
        dest = folder.parent/f'{folder.name}-review.zip'
        files = ['summary.csv', 'trials.csv', 'calibration.json']
        if include_camera_review:
            files.append('camera-review.csv')
        for r in trials:
            files.append(f"trial-{r['id']}.json")
            extra = f"brake-{r['id']}.json"
            if (folder/extra).exists():
                files.append(extra)
        with NamedTemporaryFile(dir=folder.parent, delete=False) as tmp:
            with ZipFile(tmp, 'w', ZIP_DEFLATED) as z:
                for name in files:
                    if (folder/name).is_symlink():
                        raise ValueError('不打包链接文件')
                    z.write(folder/name, name)
        Path(tmp.name).replace(dest)
        print('已在本机打包', dest)
