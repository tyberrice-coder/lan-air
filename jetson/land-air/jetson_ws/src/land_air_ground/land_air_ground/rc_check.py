"""Read-only CH11 diagnostics over a dedicated local PX4 USB connection."""
import re
import struct
import sys
import time

from .usb_mavlink import UsbBridge


# No command strings from arguments, stdin, telemetry, environment or files.
CHECKS = ('param show SYS_AUTOSTART', 'rc_input status', 'listener input_rc',
          'listener rc_channels', 'air_ground_vehicle status', 'listener land_air_status')
PROMPT = re.compile(r'(?:^|\n)\s*(?:nsh|pxh)>\s*$')
ANSI = re.compile(r'\x1b\[[0-?]*[ -/]*[@-~]')


def clean(buf):
    s = ANSI.sub('', bytes(buf).decode('ascii', 'replace')).replace('\r', '\n')
    return ''.join(c for c in s if c == '\n' or ' ' <= c <= '~')


def summary(command, result):
    """Condense one command's response for a Jetson terminal screenshot."""
    lines = [line.strip() for line in result.splitlines() if line.strip() and line.strip() != command]
    if not lines:
        return '无文本输出'  # Original CH11 print_status() can return 0 without printing.
    if 'did not match any known topics' in result:
        return '未知主题，固件没有此接口'
    if 'never published' in result:
        return '主题存在，尚未发布'
    if command == 'rc_input status':
        keep = [s.split('] ')[-1] for s in lines if 'UART' in s or 'RC state' in s]
        return ' | '.join(keep or lines[:3])
    if command.startswith('param show '):
        return ' '.join(s for s in lines if command.split()[-1] in s) or lines[0]
    if command.startswith('listener '):
        keep = []
        for s in lines:
            key = s.partition(':')[0].strip()
            if key in ('timestamp', 'timestamp_last_signal', 'channel_count', 'input_source',
                       'rc_lost', 'rc_failsafe', 'signal_lost', 'owner', 'reason', 'flags',
                       'pos3', 'pos4', 'pos5', 'target5', 'variant',
                       'fault_id', 'fault_reg', 'fault_value') or key.startswith('Instance '):
                keep.append(s)
            if key == 'channels' and command == 'listener rc_channels':
                values = re.search(r'\[([^\]]+)\]', s)
                if values:
                    ch = values.group(1).split(',')
                    keep.extend('CH%d=%s' % (i, ch[i-1].strip()) for i in (1, 2, 3, 6, 7, 8) if i <= len(ch))
        if keep:
            return '  '.join(keep)
    return ' '.join(lines[:3])[:280]


class RadioCheck(UsbBridge):
    checks = CHECKS

    def __init__(self, channel, sysid=1, clock=time.monotonic):
        super().__init__(channel, sysid, clock)
        self.armed = None
        self.console = bytearray()
        self.autostart = None
        self.samples = 0
        self.raw = None
        self.last_rc = -float('inf')
        self.last_stamp = None
        self.opened_shell = False

    def _receive(self, msg):
        if (msg.get_srcSystem(), msg.get_srcComponent()) != (self.sysid, 1):
            return
        kind = msg.get_type()
        if kind == 'HEARTBEAT' and msg.autopilot == self.proto.MAV_AUTOPILOT_PX4:
            super()._receive(msg)
            self.armed = bool(msg.base_mode & self.proto.MAV_MODE_FLAG_SAFETY_ARMED)
        elif kind == 'RC_CHANNELS' and msg.time_boot_ms != self.last_stamp:
            self.last_stamp = msg.time_boot_ms
            self.last_rc = self.clock()
            self.samples += 1
            self.raw = msg
        elif kind == 'PARAM_VALUE' and msg.param_id == 'SYS_AUTOSTART':
            if msg.param_type == self.proto.MAV_PARAM_TYPE_INT32:
                # PX4 transports INT32 params as four bytes in the float slot.
                self.autostart = struct.unpack('<i', struct.pack('<f', msg.param_value))[0]
        elif (kind == 'SERIAL_CONTROL' and msg.device == self.proto.SERIAL_CONTROL_DEV_SHELL
              and msg.flags & self.proto.SERIAL_CONTROL_FLAG_REPLY and 0 < msg.count <= 70):
            if len(self.console) + msg.count <= 8192:
                self.console.extend(bytes(msg.data[:msg.count]))

    def _check(self):
        self.poll()
        if self.error:
            raise RuntimeError(self.error)
        if self.armed:
            raise RuntimeError('飞控已解锁，停止诊断。请先按原机流程安全停机。')
        if self.armed is not None and self.clock() - self.heartbeat_at > 2.5:
            raise RuntimeError('PX4 心跳中断')

    def _console_packet(self, command=None):
        if command is not None and command != '' and command not in self.checks:
            raise ValueError('仅允许固定的只读检查')
        # CH11 supports MAVLink 2 target_system/target_component at offsets
        # 79/80. The generated pymavlink 2.4.50 method omits both extensions.
        data = b'' if command is None else (command + '\n').encode('ascii')
        flags = self.proto.SERIAL_CONTROL_FLAG_EXCLUSIVE | self.proto.SERIAL_CONTROL_FLAG_RESPOND
        payload = struct.pack('<IHBBB70sBB', 0, 0, self.proto.SERIAL_CONTROL_DEV_SHELL,
                              flags if data else 0, len(data), data, self.sysid, 1)
        msg = self.proto.MAVLink_message(self.proto.MAVLINK_MSG_ID_SERIAL_CONTROL, 'SERIAL_CONTROL')
        frame = msg._pack(self.mav, self.proto.MAVLink_serial_control_message.crc_extra, payload)
        self.write(frame)
        self.mav.seq = (self.mav.seq + 1) & 255

    def _read(self, command):
        self._check()
        self.console.clear()
        self._console_packet(command)
        end = self.clock() + 2.
        while self.clock() < end:
            self._check()
            text = clean(self.console)
            prompt = PROMPT.search(text)
            if prompt:
                # A fresh NSH may print its own prompt before our initial newline.
                if not command:
                    time.sleep(.15)
                    self._check()
                return text[:prompt.start()]
            time.sleep(.01)
        return None

    def run(self):
        until = self.clock() + 6.
        while self.armed is None and self.clock() < until:
            self._check()
            time.sleep(.01)
        if self.armed is None:
            raise RuntimeError('未收到匹配的 PX4 心跳，请先检查 bash land.sh usb')
        if not self.version2:
            raise RuntimeError('定向查询需要 MAVLink 2，请检查 USB 连接。')
        print(f'PX4 USB OK  sysid={self.sysid}  disarmed  只读检查', flush=True)
        self.mav.param_request_read_send(self.sysid, 1, b'SYS_AUTOSTART', -1)
        # End any abandoned console before the first newline. No parallel GCS.
        self._console_packet()
        time.sleep(.25)
        self.opened_shell = True
        for command in ('',) + self.checks:
            answer = self._read(command)
            if answer is None:
                print('控制台未完整响应，停止发送查询。仍显示收到的标准遥测。')
                break
            if command:
                print(command, ' -> ', summary(command, answer), flush=True)
        until = self.clock() + 1.5
        while self.clock() < until:
            self._check()
            time.sleep(.02)
        if self.autostart is not None:
            print('SYS_AUTOSTART=%d' % self.autostart)
            if self.autostart != 4001:
                print('此 CH11 启动脚本仅在 4001 下自动启动机构模块，请先核对原机配置，勿直接修改机型。')
        if self.raw is None:
            print('RC_CHANNELS 未收到。单凭遥测缺失不能判定接收机故障。')
        else:
            msg = self.raw
            values = ' '.join(f'CH{i}={getattr(msg, "chan%d_raw" % i)}'
                              for i in (1, 2, 3, 6, 7, 8) if i <= msg.chancount)
            print(f'RC_CHANNELS  frames={self.samples}  count={msg.chancount}  {values}')
            if self.samples < 2 or self.clock() - self.last_rc > .5:
                print('遥控数据没有持续更新，请核对接收机及飞控输入。')
            elif msg.chancount < 8:
                print('通道数不足 8，请核对接收机输出。')
        print('未发送控制指令。通道数值不代表已经对频或可以折叠。')

    def close(self):
        # UsbBridge.close would send a LAG1 stop. Diagnostics must never do that.
        if not self.closed:
            try:
                if self.opened_shell:
                    self._console_packet()
            finally:
                self.closed = True
                self.port.close()


class CH11RadioCheck(RadioCheck):
    # Two snapshots bracket the parameter/topic queries for a byte-count comparison.
    # USB1 has no legacy land_air_status topic.
    checks = ('rc_input status', 'param show SYS_AUTOSTART', 'param show RC_PORT_CONFIG',
              'param show RC_INPUT_PROTO', 'param show COM_RC_IN_MODE', 'listener input_rc',
              'listener rc_channels', 'air_ground_vehicle status', 'rc_input status')


def main(reader=RadioCheck):
    try:
        link = reader.open()
        try:
            link.run()
        finally:
            link.close()
    except KeyboardInterrupt:
        sys.exit('检查已中止')
    except (ImportError, OSError, RuntimeError, ValueError) as exc:
        sys.exit(f'RC CHECK: {exc}')


if __name__ == '__main__':
    main()
