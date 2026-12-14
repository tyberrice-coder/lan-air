"""CH11 ground conversion telemetry and supervised single-track pulse (LAF2)."""
import argparse
import struct
import sys
from typing import NamedTuple

from . import bench


COMMAND, REPORT, MAGIC = 0xCA75, 0xCA76, b'LAF2'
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
        if input(f'确认已拆桨、履带架空、人员远离机构、两杆回中，输入 YES 单次点动{label} > ') != 'YES':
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=['status', 'left', 'right', 'stop'])
    op = parser.parse_args().operation
    try:
        link = TrackLink.open()
        try:
            first = link.status()
            if op == 'stop':
                final = link.revoke(first)
                print('TRACK REVOKED', final.describe())
                print('已确认撤销 Jetson 接管，请保持 CH1、CH2 回中，目视确认履带停稳。')
                return
            print('TRACK STATUS', first.describe(), flush=True)
            if op == 'status':
                return
            final = link.pulse(op, first)
            print('TRACK STOP ACK', final.describe())
            print('双侧速度回读已归零，请保持 CH1、CH2 回中，目视确认履带停稳。')
            bench.verify_peaks(final, op)
        finally:
            link.close()
    except (KeyboardInterrupt, EOFError):
        sys.exit('操作中断，请保持 CH1、CH2 回中并检查实物，必要时切断驱动电源。')
    except (ImportError, ValueError, RuntimeError, OSError) as exc:
        if op == 'status':
            sys.exit(f'TRACK: {exc}')
        title = '撤销未确认' if op == 'stop' else '点动未完成'
        sys.exit(f'TRACK {title}。{exc}。请保持 CH1、CH2 回中，必要时切断驱动电源。')


if __name__ == '__main__':
    main()
