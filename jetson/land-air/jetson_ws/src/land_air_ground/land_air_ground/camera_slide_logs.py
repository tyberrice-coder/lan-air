"""Export a passive slide's diagnostic excerpts. No ROS, camera or USB access."""
import hashlib
import json
from pathlib import Path
import re
import sys
from tempfile import NamedTemporaryFile
from zipfile import ZipFile, ZIP_DEFLATED


VIO = re.compile(r'\[(?:ZUPT|init(?:-[sd])?|TIME)\]:|q_GtoI =|Setting printing level to:|subscribing to (?:cam|IMU):')
CAMERA = re.compile(r'Device USB type:|Open profile:|Set ROS param depth_module\.(?:infra|depth)_profile ')
PARAM = re.compile(r'(?:try_zupt|zupt_\w+|track_frequency|use_stereo|use_klt|num_pts|use_mask|'
                   r'fast_threshold|downsample_cameras|max_cameras|min_px_dist):\s*[-+.\w]+')
ANSI = re.compile(r'\x1b\[[0-9;]*m')


def excerpts(path, pattern):
    with path.open(encoding='utf8', errors='replace') as lines:
        for line in lines:
            match = pattern.search(ANSI.sub('', line).strip())
            if match:
                yield match.string[match.start():] + '\n'


def pack(home, name):
    if not re.fullmatch(r'slide-[a-zA-Z0-9_-]+(?:\.json)?', name):
        raise ValueError('请输入原记录的文件名，如 slide-abcdefgh')
    src = home / 'land-air-camera' / (name.removesuffix('.json') + '.json')
    raw = src.read_bytes()
    slide = json.loads(raw)
    if slide['schema'] != 'd435i-slide-v1':
        raise ValueError('需要 slide 原始记录')
    trace = slide['trace']
    saved = src.stat().st_mtime
    # v1 has monotonic stamps only. The file is written AFTER the tape prompt.
    # A valid first pose must precede the entire trace and be from this boot.
    span = trace['poses'][-1][0] - trace['poses'][0][0]
    headers = home.joinpath('.ros/handheld').glob('run-*/pose-header.log')
    candidates = [(h.stat().st_mtime, h.parent) for h in headers
                  if 'frame_id:' in h.read_text(encoding='utf8', errors='replace')]
    eligible = sorted((ts, run) for ts, run in candidates
                      if span <= saved-ts <= trace['poses'][-1][0]+1)
    if not eligible:
        raise ValueError('没有时间匹配的感知会话，请核对原记录和 ~/.ros/handheld 下的日志')
    ts, run = eligible[-1]
    if sum(1 for when, _ in eligible if ts-when < 1) != 1:
        raise ValueError('同一秒内有多份候选日志，请人工核对 run 目录')
    cfg = home / 'd435i_vio_runs/run-axwlfc2n/review40.yaml'
    settings = [m.group() for s in cfg.read_text(encoding='utf8').splitlines()
                if (m := PARAM.fullmatch(s.split('#', 1)[0].strip()))]
    vio = run/'vio.log'
    meta = dict(slide=src.name, sha256=hashlib.sha256(raw).hexdigest(), run=run.name,
                match='estimated by original file mtime, not exact synchronization',
                saved_s=saved, pose_header_mtime_s=ts, vio_mtime_s=vio.stat().st_mtime,
                config_modified_since_header=cfg.stat().st_mtime > ts, current_settings=settings)
    if meta['vio_mtime_s'] < ts - 1:
        raise ValueError('定位日志时间异常，请检查 ' + str(run))
    out = src.with_name(src.stem + '-logs.zip')
    with NamedTemporaryFile(dir=src.parent, delete=False) as tmp:
        temp = Path(tmp.name)
    try:
        with ZipFile(temp, 'w', compression=ZIP_DEFLATED) as z:
            z.writestr('profiles.txt', ''.join(excerpts(run/'camera.log', CAMERA)))
            count = accepted = poses = 0
            with z.open('vio-events.txt', 'w') as log:
                for line in excerpts(vio, VIO):
                    log.write(line.encode('utf8'))
                    count += 1
                    accepted += line.startswith('[ZUPT]: accepted')
                    poses += line.startswith('q_GtoI =')
            if not count:
                raise ValueError('没有可用的定位日志，请检查 ' + str(vio))
            meta.update(zupt_accepted=accepted, logged_poses=poses)
            z.writestr('info.json', json.dumps(meta, indent=2))
        temp.replace(out)
    finally:
        temp.unlink(missing_ok=True)
    print('按保存时间推测的感知会话，请核对', run)
    if meta['config_modified_since_header']:
        print('注意：定位启动后配置有修改，当前参数不一定等于当时参数。')
    print(f'整段日志含静置，零速接受 {accepted} 条，常规位姿日志 {poses} 条。不能仅凭总数判断误判。')
    print('已导出', out)


if __name__ == '__main__':
    try:
        pack(Path.home(), sys.argv[1])
    except (OSError, ValueError, KeyError, TypeError, IndexError) as exc:
        sys.exit(f'诊断导出未完成。{exc}')
