"""CH11 ground telemetry and one track pulse. LAF2 and LAS3 are separate protocols."""
import argparse
import struct
import sys
from typing import NamedTuple

from . import bench


COMMAND, REPORT, MAGIC = 0xCA75, 0xCA76, b'LAF2'
SOLO_COMMAND, SOLO_REPORT, SOLO_MAGIC = 0xCA79, 0xCA7A, b'LAS3'
RESPONSE = struct.Struct('<4sQQQIBBBhhhhhhB')
SOURCES = {0: '未接管', 1: '遥控', 2: 'Jetson 单次点动', 3: '标定自主'}
REASONS = {
    0: '就绪', 1: '点动不可用', 2: '遥控输入无效', 3: '飞控未确认处于锁定状态',
    4: '检查摇杆和油门', 5: '通道映射异常', 6: '请将两杆回中',
    7: '舵机模式或扭矩异常', 8: '总线故障', 9: '本次点动结束',
    10: '命令超时', 11: '等待回中', 12: '变形中', 13: '机构位置反馈异常',
    14: '手动驾驶', 15: '等待摇杆回中或状态稳定', 16: '未进入地面模式',
    17: '标定自主模式', 18: '请先切出地面模式再重新进入',
    19: '等待履带停稳', 20: '已撤销 Jetson 接管',
    21: '检测过遥控信号，须断电重启', 22: '等待无遥控台架自检',
    23: '未确认已折叠至地面姿态', 24: '外部停车',
}


class TrackStatus(NamedTuple):
    stamp: int
    epoch: int
    session: int
    seq: int
    flags: int
    channel: int
    reason: int
    left: int
    right: int
    pos3: int
    pos4: int
    pos5: int
    target5: int
    source: int

    def aligned(self):
        return (self.target5 in (910, 2050) and abs(self.pos3 - 1141) <= 35
                and abs(self.pos4 - 2959) <= 35 and abs(self.pos5 - self.target5) <= 35)

    def describe(self):
        def sample(value):
            return '无采样' if value == bench.NO_SAMPLE else str(value)
        return (f'flags={self.flags:#04x} source={self.source} {SOURCES.get(self.source, "未知")} '
                f'reason={self.reason} {REASONS.get(self.reason, "未知状态")}  '
                f'位置/目标 ID3={sample(self.pos3)}/1141 ID4={sample(self.pos4)}/2959 '
                f'ID5={sample(self.pos5)}/{sample(self.target5)} '
                f'{"位置已到位" if self.aligned() else "未确认到位"}  '
                f'原始速度峰值 ID1={sample(self.left)} ID2={sample(self.right)}')


class TrackLink(bench.BenchLink):
    wire_command, wire_report, wire_magic = COMMAND, REPORT, MAGIC
    wire_response, status_type = RESPONSE, TrackStatus
    recover = '保持 CH1、CH2 回中'
    diagnostics = '，再执行 bash land.sh rc 检查飞控状态'
    notice = 'LAF2 仅用于 CH11-RC3 / FOLD2。遥控器负责变形，无需额外授权通道。'
    confirmation = 'YES'
    precautions = '确认已拆桨、履带架空、人员远离机构、两杆回中'
    stop_timeout = .35
    stop_reasons = (0, 9, 19)

    def _eligible(self, s):
        # A delayed idle sample is valid only until the first session ACK.
        return (s.channel == 0 and s.source == (2 if s.session else 0)
                and s.aligned() and s.target5 == self.target5)

    def _check_idle(self, s):
        self.poll()
        now = self.clock()
        if self.error or self.armed or not self.version2 or now - self.heartbeat_at >= 2.5:
            raise RuntimeError(self.error or '飞控心跳失效或已解锁')
        if s is not self.report or now - self.received_at >= .095:
            raise RuntimeError('状态已过期，请重新查询')
        if not self._eligible(s) or (s.session, s.seq, s.flags, s.reason) != (0, 0, bench.READY, 0):
            raise RuntimeError(f'未满足地面点动条件。{s.describe()}')

    def pulse(self, side, first):
        if side not in ('left', 'right'):
            raise ValueError('请选择 left 或 right')
        self.target5 = first.target5
        self._check_idle(first)
        if not sys.stdin.isatty():
            raise RuntimeError('点动必须在交互终端现场确认')
        label = '左侧 ID1' if side == 'left' else '右侧 ID2'
        if input(f'{self.precautions}，输入 {self.confirmation} 单次点动{label} > ') != self.confirmation:
            raise RuntimeError('已取消点动')
        # The operator may have spent seconds at the prompt. Refresh the board
        # challenge and require the exact same ground-mode epoch and posture.
        bench.sleep(bench.PERIOD)
        current = self.status()
        self._check_idle(current)
        if current.epoch != first.epoch:
            raise RuntimeError('确认期间飞控状态已切换，请重新检查')
        return super().pulse(side, current)

    def revoke(self, first):
        # session=0, seq=1 revokes. All-zero queries never request a session.
        if first is not self.report or self.clock() - self.received_at >= .095:
            raise RuntimeError('撤销请求前的状态已过期')
        self._request(0, first.epoch, first.stamp, 1)
        previous = first
        deadline = self.clock() + .35
        while self.clock() < deadline:
            s = self._wait(previous, .075, query_again=True)
            if (s.epoch != first.epoch and not s.flags & 0x40
                    and (s.channel, s.session, s.seq, s.source, s.reason) == (0, 0, 1, 0, 20)):
                return s
            previous = s
            bench.sleep(bench.PERIOD)
            self._query()
        raise RuntimeError('未收到本次撤销回执')


class SoloStatus(TrackStatus):
    def describe(self):
        text = super().describe()
        if self.reason in (11, 15):
            return text.replace(REASONS[self.reason], '等待台架稳定，稍后再次查询')
        return text


class SoloLink(TrackLink):
    """Explicit opt-in for the stand-alone, mechanically secured bench image."""

    wire_command, wire_report, wire_magic = SOLO_COMMAND, SOLO_REPORT, SOLO_MAGIC
    status_type = SoloStatus
    recover = '确认独立断电开关在手边'
    notice = ('LAS3 仅用于无遥控架空台架。不能遥控停车，须具备独立断电手段。'
              '状态位 0x17/0x57 只表明台架就绪/点动中，不表示接收到遥控信号。')
    confirmation = 'SOLO'
    precautions = ('无遥控点动。确认已拆桨、预先折叠至地面姿态、机械固定、两侧履带架空，'
                   '人员远离机构，独立断电开关在手边')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--solo', action='store_true', help='LAS3 无遥控预折叠台架专版')
    parser.add_argument('operation', choices=['status', 'left', 'right', 'stop'])
    args = parser.parse_args()
    op = args.operation
    cls, tag = (SoloLink, 'SOLO') if args.solo else (TrackLink, 'TRACK')
    try:
        link = cls.open()
        try:
            first = link.status()
            if op == 'stop':
                final = link.revoke(first)
                print(f'{tag} REVOKED', final.describe())
                print(f'已确认撤销 Jetson 接管，请{cls.recover}，目视确认履带停稳。')
                return
            print(cls.notice)
            print(f'{tag} STATUS', first.describe(), flush=True)
            if op == 'status':
                return
            final = link.pulse(op, first)
            print(f'{tag} STOP ACK', final.describe())
            print(f'双侧速度回读已归零，请{cls.recover}，目视确认履带停稳。')
            bench.verify_peaks(final, op)
        finally:
            link.close()
    except (KeyboardInterrupt, EOFError):
        sys.exit(f'操作中断，请{cls.recover}并检查实物，必要时切断驱动电源。')
    except (ImportError, ValueError, RuntimeError, OSError) as exc:
        if op == 'status':
            sys.exit(f'{tag}: {exc}')
        title = '撤销未确认' if op == 'stop' else '点动未完成'
        sys.exit(f'{tag} {title}。{exc}。请{cls.recover}，必要时切断驱动电源。')


if __name__ == '__main__':
    main()
