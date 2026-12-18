"""D435i planar ground measurements. All timestamps in host monotonic seconds.

Pose rows are t, IMU xyz, xyzw quaternion, max position sigma.
IMU rows are t, angular velocity xyz, specific force xyz in optical coordinates.
"""
from dataclasses import asdict, dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .control import IMU_R_LINK, IMU_T_LINK


@dataclass(frozen=True)
class Mount:
    xyz_cm: list
    rpy_deg: list = None
    yaw_deg: float = 0.

    def __post_init__(self):
        for v in [self.xyz_cm] + ([] if self.rpy_deg is None else [self.rpy_deg]):
            if (not isinstance(v, list) or len(v) != 3 or
                    not all(type(x) in (float, int) and math.isfinite(x) for x in v)):
                raise ValueError('安装参数需要三个有限数值')
        if (max(map(abs, self.xyz_cm)) > 200 or self.xyz_cm[2] <= 0 or
                not math.isfinite(self.yaw_deg) or abs(self.yaw_deg) > 45 or
                (self.rpy_deg is not None and (self.yaw_deg or max(map(abs, self.rpy_deg)) > 45))):
            raise ValueError('请核实相机安装高度、位置单位和朝向。仅支持大致向前安装')

    def settings(self):
        return asdict(self)


@dataclass(frozen=True)
class CameraOrigin:
    """Ground projection of camera_link. No vehicle installation measurement."""
    rpy_deg = None
    yaw_deg = 0.

    def settings(self):
        return {'origin': 'camera_link'}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def arrays(p, i):
    p, i = np.asarray(p, dtype=float), np.asarray(i, dtype=float)
    for a, size, count, gap, name in ((p, 9, 8, .22, 'VIO'), (i, 7, 30, .085, 'IMU')):
        require(a.ndim == 2 and a.shape[1] == size and len(a) >= count and np.isfinite(a).all(),
                name+' 样本不足或数值无效')
        dt = np.diff(a[:, 0])
        require(np.all((dt > 0) & (dt <= gap)), name+' 时间戳中断或倒退')
    require(np.all((p[:, 8] > 0) & (p[:, 8] <= .18)), 'VIO 位置协方差异常')
    require(np.max(np.abs(np.linalg.norm(p[:, 4:8], axis=1)-1)) < .02, '姿态四元数无效')
    return p, i


def level(p, i, mount):
    """Learn roll/pitch on level ground, keeping yaw fixed to the installation."""
    accel = np.mean(i[:, 4:7], axis=0)
    require(8.8 < np.linalg.norm(accel) < 10.8, '请静置相机，检查 IMU 加速度单位')
    up = accel / np.linalg.norm(accel)
    bias = np.mean(i[:, 1:4], axis=0)
    require(np.linalg.norm(bias) < .10 and np.max(np.std(i[:, 1:4], axis=0)) < .035,
            '起点陀螺仪不稳，请静置')
    R = Rotation.from_quat(p[:, 4:8]).mean()
    require(np.dot(R.apply(up), [0, 0, 1]) > math.cos(math.radians(10)),
            'VIO 竖直方向和 IMU 不一致，请检查初始化与坐标系')
    if mount.rpy_deg is None:
        roll, pitch, _ = (R * IMU_R_LINK).as_euler('xyz', degrees=True)
        require(max(abs(roll), abs(pitch)) <= 45, '安装角度过大，请检查坐标系')
        rpy = [float(roll), float(pitch), mount.yaw_deg]
    else:
        rpy = mount.rpy_deg
    return rpy, up, bias


def base_rotation(rot, rpy):
    return rot * IMU_R_LINK * Rotation.from_euler('xyz', rpy, degrees=True).inv()


def base_track(p, mount, rpy):
    rot = Rotation.from_quat(p[:, 4:8])
    base = base_rotation(rot, rpy)
    xyz = p[:, 1:4] + rot.apply(IMU_T_LINK)
    if not isinstance(mount, CameraOrigin):
        xyz -= base.apply(np.array(mount.xyz_cm)/100)
    mats = base.as_matrix()
    require(np.min(mats[:, 2, 2]) >= math.cos(math.radians(12)), '机体倾斜或安装参数异常')
    yaw = np.unwrap(np.arctan2(mats[:, 1, 0], mats[:, 0, 0]))
    dt = np.diff(p[:, 0])
    require(np.all(np.linalg.norm(np.diff(xyz, axis=0), axis=1) <= .018 + .65*dt),
            '车体位置跳变，请检查定位')
    require(np.all(np.abs(np.diff(yaw)) <= .04 + 3.5*dt), '航向跳变')
    require(np.ptp(xyz[:, 2]) < .05, '高度漂移或场地不平')
    return xyz, yaw


def position_sensitivity(poses, imu, start, rpy):
    """Worst-case horizontal error per cm of constant XYZ error, with angles fixed.

    Use the same windows and coordinate-wise medians as estimate. A constant
    rotation matrix term cancels between the windows. Bound the residual in
    each axis before the first median and after rotating for the final median.
    """
    p = np.asarray(poses, dtype=float)
    t = p[:, 0]
    pre, post = windows(t, start, min(t[-1], imu[-1][0]))
    mats = base_rotation(Rotation.from_quat(p[:, 4:8]), rpy).as_matrix()
    yaw = np.median(np.unwrap(np.arctan2(mats[:, 1, 0], mats[:, 0, 0]))[pre])
    c, s = math.cos(yaw), math.sin(yaw)
    local = np.array([[c, s], [-s, c]])
    residual = mats[:, :2] - mats[pre, :2].mean(axis=0)
    before = np.linalg.norm(residual[pre], axis=2).max(axis=0)
    after = np.linalg.norm(local @ residual[post], axis=2).max(axis=0)
    return float(np.linalg.norm(abs(local) @ before + after))


def still(t, xyz, yaw, label):
    require(len(t) >= 7 and t[-1]-t[0] >= .50, label+' 静止样本不足')
    spread = np.max(np.linalg.norm(xyz - np.median(xyz, axis=0), axis=1))
    require(spread <= .012 and np.ptp(yaw) <= math.radians(1.0), label+' 位姿不稳，疑似漂移或未停稳')
    return spread


def stationary(p, i, mount):
    p, i = arrays(p, i)
    require(i[-1, 0]-i[0, 0] >= .50, 'IMU 静止时间不足')
    rpy, up, bias = level(p, i, mount)
    xyz, yaw = base_track(p, mount, rpy)
    spread = still(p[:, 0], xyz, yaw, '起点')
    return rpy, up, bias, spread


def windows(t, start, end):
    return (t >= start-1.) & (t <= start-.04), (t >= end-.82) & (t <= end)


def estimate(poses, imu, mount, start, cue, window, kind):
    """Use yaw unwrapping, two settled medians and a debiased gyro comparison."""
    p, i = arrays(poses, imu)
    t, u = p[:, 0], i[:, 0]
    require(kind in ('forward', 'left', 'right', 'hand') and
            0 <= window < .35 and start < cue and np.isfinite([start, cue, window]).all(),
            '测量时标无效')
    end = min(t[-1], u[-1])
    pre, post = windows(t, start, end)
    ref, after = windows(u, start, end)
    require(end >= cue+1.35 and min(np.count_nonzero(post), np.count_nonzero(pre)) >= 7 and
            np.count_nonzero(after) >= 30 and t[pre][-1] >= start-.24 and t[post][-1] >= end-.20,
            '没有覆盖完整的起停窗口')
    rpy, up, bias, noise0 = stationary(p[pre], i[ref], mount)
    xyz, yaw = base_track(p, mount, rpy)
    noise1 = still(t[post], xyz[post], yaw[post], '终点')
    require(np.linalg.norm(np.mean(i[after, 1:4], axis=0) - bias) < .035 and
            np.max(np.std(i[after, 1:4], axis=0)) < .04, '终点陀螺仪不稳定')
    initial = np.median(yaw[pre])
    c, s = math.cos(initial), math.sin(initial)
    xy = (xyz[:, :2]-np.median(xyz[pre, :2], axis=0)) @ np.array([[c, -s], [s, c]]) * 100
    x, y = np.median(xy[post], axis=0)
    delta = yaw - initial
    omega = (i[:, 1:4]-bias) @ up
    integrated = np.r_[0., np.cumsum(.5*(omega[:-1]+omega[1:])*np.diff(u))]
    gyro = np.interp(t, u, integrated)
    gyro -= np.median(gyro[pre])
    deg = float(np.degrees(np.median(delta[post])))
    gyro_deg = float(np.degrees(np.median(gyro[post])))
    err = abs(deg-gyro_deg)
    require(err <= max(2., .07*abs(deg)) and
            np.max(np.abs(np.degrees(delta-gyro))) <= max(6., .11*abs(deg)),
            f'角度不一致。VIO {deg:+.2f}°，陀螺积分 {gyro_deg:+.2f}°，放弃本趟')
    noise_cm = float(100*max(noise0, noise1))
    camera = isinstance(mount, CameraOrigin)
    result = dict(vio_deg=deg, gyro_deg=gyro_deg, disagreement_deg=err,
                  static_noise_cm=noise_cm, peak_yaw_deg=float(np.max(np.abs(np.degrees(delta)))),
                  resolved_rpy_deg=rpy, gyro_bias_rps=bias.tolist(),
                  pose_count=len(t), imu_count=len(u))
    if camera:
        result.update(camera_dx_cm=float(x), camera_dy_cm=float(y))
    else:
        result.update(center_dx_cm=float(x), center_dy_cm=float(y))
    if kind == 'forward':
        require(x > max(1., 3*noise_cm) and abs(y) <= max(4., x*.45) and abs(deg) <= 18,
                '前进量不足、方向错误或偏离过大')
        require(np.max(np.abs(delta)) < math.radians(25) and
                np.max(np.maximum.accumulate(xy[:, 0])-xy[:, 0]) < 3.,
                '前进轨迹异常或发生倒退')
        # The first zero command occurred within the host polling bracket.
        # A short residual below the pose/time uncertainty must stay unknown.
        at = np.interp([cue-window, cue-window/2, cue], t, xy[:, 0])
        coast = float(x-at[1])
        around = (t >= cue-window-.20) & (t <= cue+.20)
        uncertainty = max(.25, 2*noise_cm, abs(float(at[2]-at[0]))/2)
        valid = (np.count_nonzero(around) >= 3 and window <= .15 and
                 uncertainty < coast <= x and x >= max(at))
        result.update(x_cm=float(x), y_cm=float(y), yaw_deg=deg,
                      stop_cm=coast if valid else None, stop_uncertainty_cm=uncertainty)
    elif kind != 'hand':
        sign = 1 if kind == 'left' else -1
        require(sign*deg >= 3. and sign*gyro_deg > 0, '转角太小或实际转向错误')
        if camera:
            # An offset camera traces an arc. Only measure the rotation here.
            result['camera_excursion_cm'] = float(np.max(np.linalg.norm(xy, axis=1)))
        else:
            require(np.max(np.linalg.norm(xy, axis=1)) < 15., '原地转向的中心偏移过大，请检查安装位置和打滑')
        directed = sign*delta
        require(np.max(np.maximum.accumulate(directed)-directed) < math.radians(4), '转向中发生明显反转')
        result['angle_deg'] = abs(deg)
    return result
