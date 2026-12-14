"""Ground handshake shared by USB and the optional legacy DDS adapter."""

import math
import secrets
import time


LEASE_US = 150_000
STATUS_MAX_US = 200_000
MAX_TRACK_MPS = 0.30


class LinkGate:
    """Check bidirectional liveness with local monotonic send times, not just RX."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.session_id = secrets.randbits(64) or 1
        self.sequence = 0
        self.epoch = 0
        self.active = False
        self._pending = {}
        self._ack = 0
        self._stamp = 0
        self._status_deadline = 0.0
        self._problem = 'waiting for PX4 ground status'
        self._fault = ''

    def reset(self):
        """Only call on a new operator request, after stopping the previous run."""
        if not self.active:
            self._fault = ''

    def _check(self, now):
        if self._problem:
            return self._problem
        if now >= self._status_deadline:
            return 'PX4 status timeout'
        ack = self._pending.get(self._ack)
        if ack is None or now - ack[0] >= LEASE_US / 1e6:
            return 'PX4 command ACK timeout'
        if not self.active and ack[1]:
            return 'waiting for PX4 stop ACK'
        return ''

    @property
    def reason(self):
        problem = self._check(self.clock())
        if self.active and problem and not self._fault:
            self._fault = problem
        return self._fault or problem

    def _validate(self, status, wall_us):
        # USB uses PX4 boot-time challenges and local round-trip bounds.
        # DDS supplies a synchronized wall clock, so check its absolute age too.
        age_us = 0 if wall_us is None else wall_us - status.timestamp
        if not -20_000 <= age_us < STATUS_MAX_US or status.timestamp <= self._stamp:
            return 'stale or unsynchronized PX4 timestamp'
        self._stamp = status.timestamp
        self._status_deadline = self.clock() + (STATUS_MAX_US - max(0, age_us)) / 1e6
        if self.epoch != status.mode_epoch:
            self.epoch = status.mode_epoch
            self._pending.clear()
            self._ack = 0
            return 'PX4 authority epoch changed'
        if not self.epoch or not status.ground_mode or not status.propulsion_inhibited:
            return 'PX4 ground configuration not confirmed'
        if not status.rc_valid or not status.auto_permitted or status.manual_override:
            return 'PX4 ground permission denied or RC takeover'
        if status.fault_flags:
            return f'PX4 ground fault {status.fault_flags:#x}'
        if status.ack_session_id != self.session_id or status.ack_sequence < self._ack:
            return 'waiting for PX4 session ACK'
        ack = self._pending.get(status.ack_sequence)
        if ack is None or status.tracks_active != ack[1]:
            return 'PX4 ACK or control source mismatch'
        self._ack = status.ack_sequence
        return ''

    def observe(self, status, wall_us):
        # A late packet must not conceal an interruption between controller ticks.
        before = self.reason
        self._problem = self._validate(status, wall_us)
        if self.active and not self._fault:
            self._fault = before or self._problem or self._check(self.clock())

    def command(self, left, right, enable):
        now = self.clock()
        if enable and not all(math.isfinite(v) and abs(v) <= MAX_TRACK_MPS for v in (left, right)):
            self._fault = 'invalid or excessive track speed'
        problem = self.reason
        self.active = bool(enable and not problem)
        self.sequence += 1
        self._pending = {seq: data for seq, data in self._pending.items()
                         if now - data[0] < LEASE_US / 1e6}
        self._pending[self.sequence] = (now, self.active)
        if not self.active:
            return 0.0, 0.0, False
        return float(left), float(right), True


class GroundBridge:
    """Use from a single-threaded hardware node at 20 Hz, including idle ticks."""

    def __init__(self, node):
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        try:
            from px4_msgs.msg import MechanismStatus, TrackSetpoint
        except ImportError as exc:
            raise RuntimeError('Build and source px4_msgs with both land-air interfaces first') from exc
        self._node = node
        self._gate = LinkGate()
        self._message = TrackSetpoint
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self._publisher = node.create_publisher(TrackSetpoint, '/fmu/in/track_setpoint', qos)
        self._subscription = node.create_subscription(
            MechanismStatus, '/fmu/out/mechanism_status', self._receive, qos)

    def _receive(self, msg):
        self._gate.observe(msg, self._node.get_clock().now().nanoseconds // 1000)

    @property
    def reason(self):
        return self._gate.reason

    def ready(self):
        return not self.reason

    def reset(self):
        self._gate.reset()

    def send(self, left_mps, right_mps, enable):
        command = self._message()
        command.timestamp = self._node.get_clock().now().nanoseconds // 1000
        command.session_id = self._gate.session_id
        command.mode_epoch = self._gate.epoch
        command.valid_for_us = LEASE_US
        command.left_mps, command.right_mps, command.enable = self._gate.command(
            left_mps, right_mps, enable)
        command.sequence = self._gate.sequence
        self._publisher.publish(command)

    def close(self):
        if self._node.context.ok():
            self.send(0.0, 0.0, False)
