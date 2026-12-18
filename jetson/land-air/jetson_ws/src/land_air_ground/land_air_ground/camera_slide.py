"""Passive D435i translation check. No actuator, serial or vehicle interface."""
from collections import deque
import json
from pathlib import Path
import sys
from tempfile import NamedTemporaryFile
import time

import numpy as np

from .camera_measure import CameraOrigin, estimate, require, windows
from .camera_stream import Feed, live
from .sensors import image_array


def tiles(msg):
    """Nine small spatial medians in cm, for a textured wall facing the camera."""
    z = image_array(msg, True)
    h, w = z.shape
    middle = z[h//3:2*h//3:3, w//3:2*w//3:3].astype(float)
    middle *= .1 if msg.encoding == '16UC1' else 100.
    result = []
    for row in np.array_split(middle, 3):
        for area in np.array_split(row, 3, axis=1):
            valid = area[np.isfinite(area) & (area > 0)]
            result.append(float(np.median(valid)) if valid.size >= .6*area.size else None)
    return result


class SlideFeed(Feed):
    def __init__(self, mount):
        super().__init__(mount)
        self.extra = {key: deque(maxlen=4800) for key in ('left', 'right', 'depth')}

    def sample(self, key, msg):
        # The ROS executor is single-threaded. Only keep accepted frames.
        before = self.ok[key]
        super().sample(key, msg)
        if key in self.extra and self.ok[key] > before:
            item = [self.last[key]]
            if key == 'depth':
                item.extend(tiles(msg))
            with self.lock:
                self.extra[key].append(item)

    def observations(self, trace):
        with self.lock:
            return {key: [item for item in items if trace['start']-1.05 <= item[0] <= trace['poses'][-1][0]]
                    for key, items in self.extra.items()}


def rates(records):
    times = np.array([s[0] for s in records])
    require(len(times) >= 2 and np.all(np.diff(times) > 0), '话题时间戳不足或倒退')
    return dict(hz=float((len(times)-1)/(times[-1]-times[0])),
                max_gap_ms=float(1000*np.max(np.diff(times))))


def depth_check(frames, start, end):
    """Only report axial range change if the endpoint patches agree."""
    d = np.asarray(frames, dtype=float)
    medians = []
    for mask in windows(d[:, 0], start, end):
        block = d[mask, 1:]
        if len(block) < 7 or np.ptp(d[mask, 0]) < .5:
            return dict(issue='起止深度覆盖不足')
        if np.min(np.isfinite(block).mean(axis=0)) < .7:
            return dict(issue='中心九区有深度空洞')
        m = np.nanmedian(block, axis=0)
        if np.ptp(m) > 5. or np.nanpercentile(np.abs(block-m), 90) > 1.5:
            return dict(issue='目标可能倾斜、深度不均或没有静止')
        medians.append(m)
    diff = medians[0]-medians[1]
    if np.ptp(diff) > 2.:
        return dict(issue='各区距离变化不一致')
    return dict(axial_cm=float(np.median(diff)), spread_cm=float(np.ptp(diff)))


def analyze(trace, extra, cm):
    require(np.isfinite(cm) and 0 < cm <= 200, '请输入实际前移厘米数')
    require(0 < trace['cue']-trace['start'] <= 35, '平移时间需在 35 秒内，请重新采集')
    vio = estimate(**trace, mount=CameraOrigin(), kind='hand')
    end = min(trace['poses'][-1][0], trace['imu'][-1][0])
    streams = dict(extra, pose=trace['poses'], imu=trace['imu'])
    timing = {k: rates(v) for k, v in streams.items()}
    depth = depth_check(extra['depth'], trace['start'], end)
    return dict(schema='d435i-slide-v1', origin='camera_link', tape_forward_cm=cm,
                vio=vio, depth=depth, timing=timing, trace=trace, observations=extra)


def main():
    print('无动力平移复核。只订阅相机和定位，不接飞控。请隔离全部驱动动力。')
    print('相机固定在可平移的平板上，对准约 1.5 m 外有纹理的静止平墙，镜头正对墙面。')
    with live(CameraOrigin(), feed_factory=SlideFeed) as feed:
        input('标好起点，保持静止，按回车开始 > ')
        feed.begin()
        input('沿直尺向前平移约 30 cm，用时约 7 秒，不转向。停稳后按回车，继续静置两秒 > ')
        trace = feed.finish(time.monotonic(), 0.)
        extra = feed.observations(trace)
    cm = float(input('卷尺量同一个标记沿直线的实际前移，输入厘米数 > '))
    data = analyze(trace, extra, cm)
    v, z = data['vio'], data['depth']
    print(f"卷尺 {cm:.2f} cm，VIO 前移 {v['camera_dx_cm']:.2f} cm，左移 {v['camera_dy_cm']:+.2f} cm，"
          f"最大航向变化 {v['peak_yaw_deg']:.2f}°")
    if 'issue' in z:
        print('深度对照不可用。'+z['issue'])
    else:
        print(f"平墙轴向距离减少 {z['axial_cm']:.2f} cm，各区变化极差 {z['spread_cm']:.2f} cm。"
              '仅供前向对照，不能测左移。')
    print('接收频率 '+', '.join(f"{k} {val['hz']:.1f} Hz" for k, val in data['timing'].items()))
    root = Path.home()/'land-air-camera'
    root.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile('w', prefix='slide-', suffix='.json', dir=root, encoding='utf8', delete=False) as f:
        json.dump(data, f, allow_nan=False, ensure_ascii=False)
    print('已保存', f.name, '。仅供复核，无图像，不计入标定。')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, EOFError, RuntimeError, ImportError, KeyboardInterrupt) as exc:
        sys.exit(f'平移复核中止。{exc} 未连接飞控。')
