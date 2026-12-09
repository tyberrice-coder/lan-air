"""Kinematic plant for RViz. Wheel speeds and joint angle are plant states."""
from copy import copy
from math import atan2, ceil, cos, hypot, isfinite, pi, sin

from .model import (GROUND_BASE_Z, Config, Sample, _pose_clear, base_height, body_pose_clear,
                    ground_morph_clear, has_reverse_ground_motion)


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def limit(value, maximum):
    return min(maximum, max(-maximum, value))


def approach(value, target, maximum_change):
    return value + limit(target - value, maximum_change)


class Motion:
    """Track the time-indexed reference without replacing the simulated pose."""

    def __init__(self, start, config: Config):
        self.cfg = config
        self.x, self.y, self.yaw = start
        self.z, self.alpha = 0.0, -pi / 2
        self.left = self.right = 0.0
        self.vx = self.vy = self.vz = self.omega = 0.0
        self.base_vz = self.alpha_rate = 0.0
        self.mode = "GROUND"
        self.reference = Sample(self.x, self.y, 0.0, self.yaw, self.alpha, self.mode, 0.0)
        self.path = []
        self.running = False
        self.stopping = False
        self.index = 0
        self.clock = 0.0

    @property
    def morphology_mode(self):
        if abs(self.alpha+pi/2) < 1e-6:
            return "FOLDED"
        if abs(self.alpha) < 1e-6:
            return "OPEN"
        return "OPENING" if self.alpha_rate >= 0.0 else "CLOSING"

    def morph_on_ground(self, world, want_open):
        """Start a stationary fold/unfold after checking the whole swept angle."""
        if (self.running or self.mode != "GROUND" or abs(self.z) > 0.001
                or max(abs(self.left), abs(self.right)) > 1e-5):
            raise ValueError("Ground morphing requires a stationary robot on the ground")
        if not isfinite(self.cfg.morph_rate) or self.cfg.morph_rate <= 0:
            raise ValueError("morph_rate must be positive and finite")
        target = 0.0 if want_open else -pi/2
        if abs(target-self.alpha) < 1e-8:
            return False
        if not ground_morph_clear(world, self.x, self.y, self.yaw, self.alpha, target, self.cfg):
            raise ValueError("The ground fold/unfold sweep intersects the map or leaves the bounds")
        duration = abs(target-self.alpha)/self.cfg.morph_rate
        self.follow([Sample(self.x, self.y, self.z, self.yaw, self.alpha, "GROUND", 0.0),
                     Sample(self.x, self.y, self.z, self.yaw, target, "MORPH_GROUND", duration),
                     Sample(self.x, self.y, self.z, self.yaw, target, "GROUND", duration+0.04)])
        return True

    def follow(self, path):
        if not path or any(b.t <= a.t for a, b in zip(path, path[1:])):
            raise ValueError("Expected a non-empty, strictly timed trajectory")
        if self.cfg.forward_only and has_reverse_ground_motion(path):
            raise ValueError("Front-camera navigation requires forward ground motion")
        a = path[0]
        if (hypot(self.x - a.x, self.y - a.y) > 0.01 or abs(self.z - a.z) > 0.01
                or abs(wrap(self.yaw - a.yaw)) > 0.04 or abs(self.alpha - a.alpha) > 0.04):
            raise ValueError("New trajectory has a discontinuous start")
        self.path, self.index, self.clock = path, 0, a.t
        self.reference, self.running = a, len(path) > 1
        self.stopping = False

    def stop_for_new_goal(self, world):
        """Brake on a checked ground arc, retaining the actual pose and track speeds."""
        if self.stopping:
            return True
        if (self.mode != 'GROUND' or abs(self.z) > 1e-6 or abs(self.alpha + pi/2) > 1e-6
                or (self.index + 1 < len(self.path) and self.path[self.index + 1].mode == 'MORPH_GROUND')):
            return False
        stop_time = max(abs(self.left), abs(self.right)) / self.cfg.track_accel
        origin = Sample(self.x, self.y, self.z, self.yaw, self.alpha, 'GROUND', 0.)
        path = [origin]
        speed = (self.left+self.right)/2
        turn_rate = (self.right-self.left)/self.cfg.track_width
        count = ceil(stop_time/.015)
        for i in range(1, count+1):
            t = stop_time*i/count
            # Scale both track rates linearly to zero. Their ratio and hence
            # the curvature stay constant throughout this braking manoeuvre.
            travel = t*(1.-.5*t/stop_time)
            half_turn = .5*turn_rate*travel
            sinc = sin(half_turn)/half_turn if abs(half_turn) > 1e-8 else 1.
            x = self.x+speed*travel*sinc*cos(self.yaw+half_turn)
            y = self.y+speed*travel*sinc*sin(self.yaw+half_turn)
            yaw = wrap(self.yaw+2*half_turn)
            if not _pose_clear(world, x, y, base_height(self.alpha), yaw, self.alpha, .008, 0.):
                return False
            path.append(Sample(x, y, self.z, yaw, self.alpha, 'GROUND', t))
        self.follow(path)
        self.stopping = True
        return True

    def advance(self, seconds):
        self._advance_steps(seconds, None)

    def advance_checked(self, seconds, world):
        """Commit each tracking step only after its actual swept poses pass the observed map."""
        preview = copy(self)  # The reference path is read-only throughout integration.

        def commit(dt):
            if not self._tracking_sweep_clear(preview, dt, world):
                self.running = self.stopping = False
                self.left = self.right = self.vx = self.vy = self.vz = self.omega = 0.
                self.base_vz = self.alpha_rate = 0.
                self.reference = Sample(self.x,self.y,self.z,self.yaw,self.alpha,self.mode,self.clock)
                return False
            vars(self).update(vars(preview))
            return True

        return preview._advance_steps(seconds, commit)

    def _tracking_sweep_clear(self, end, dt, world):
        """Sample the plant's actual constant twist / aerial translation and arm motion."""
        turn, morph = wrap(end.yaw-self.yaw), end.alpha-self.alpha
        travel = hypot(end.x-self.x,end.y-self.y,end.z-self.z)
        count = max(1, ceil(travel/.004), ceil(abs(turn)/.008), ceil(abs(morph)/.008))
        on_ground = end.mode in ('GROUND', 'MORPH_GROUND')
        speed = (end.left + end.right)/2
        for j in range(count+1):
            u = j/count
            yaw, alpha = self.yaw+u*turn, self.alpha+u*morph
            if on_ground:
                half_turn = .5*u*turn
                sinc = sin(half_turn)/half_turn if abs(half_turn)>1e-8 else 1.
                distance = speed*dt*u*sinc
                x = self.x+distance*cos(self.yaw+half_turn)
                y = self.y+distance*sin(self.yaw+half_turn)
            else:
                x, y = self.x+u*(end.x-self.x), self.y+u*(end.y-self.y)
            # Inspect the exact state that would be committed at the endpoint.
            if j == count:
                x, y, yaw, alpha = end.x, end.y, end.yaw, end.alpha
            relative_z = self.z+u*(end.z-self.z)
            mode = self.mode if j==0 else end.mode
            root_z = relative_z + (base_height(alpha) if mode in ('GROUND','MORPH_GROUND') else GROUND_BASE_Z)
            if not body_pose_clear(world, x, y, root_z, yaw, alpha):
                return False
        return True

    def _advance_steps(self, seconds, commit):
        # Split clock ticks at reference knots. One long GUI scheduling delay
        # must not become a large Euler step or skip a morphology event.
        while self.running and seconds > 1e-8:
            if self.index + 1 == len(self.path):
                dt = min(0.02, seconds)
                self._finish(dt)
            else:
                a, b = self.path[self.index:self.index+2]
                dt = min(0.02, seconds, b.t - self.clock)
                if dt <= 1e-9:
                    self.index += 1
                    self.clock = b.t
                    continue
                duration = b.t - a.t
                tau = (self.clock - a.t) / duration
                ref = self._interpolate(a, b, tau)
                self.reference = self._interpolate(a, b, min(1.0, tau + dt/duration))
                self.mode = b.mode
                previous_alpha = self.alpha
                self.alpha = approach(self.alpha, self.reference.alpha, self.cfg.morph_rate * dt)
                self.alpha_rate = (self.alpha-previous_alpha)/dt
                dx, dy = (b.x-a.x)/duration, (b.y-a.y)/duration
                yaw_rate = wrap(b.yaw-a.yaw)/duration
                ex, ey = ref.x-self.x, ref.y-self.y
                if self.mode in ("GROUND", "MORPH_GROUND"):
                    # Mid-interval tangent recovers the signed axle advance even
                    # in reverse. The feedback error is expressed in body axes.
                    heading = a.yaw + 0.5*wrap(b.yaw-a.yaw)
                    feed = dx*cos(heading) + dy*sin(heading)
                    along = cos(self.yaw)*ex + sin(self.yaw)*ey
                    lateral = -sin(self.yaw)*ex + cos(self.yaw)*ey
                    v = feed + 2.5*along
                    yaw = yaw_rate + 3.5*wrap(ref.yaw-self.yaw) + 5.0*feed*lateral
                    self._ground(v, yaw, dt)
                    self.base_vz = ((base_height(self.alpha)-base_height(previous_alpha))/dt
                                    if self.alpha != previous_alpha else 0.0)
                else:
                    vx, vy = dx + 2.5*ex, dy + 2.5*ey
                    turn = yaw_rate + 3.5*wrap(ref.yaw-self.yaw)
                    if self.cfg.face_motion:
                        speed = hypot(dx,dy)
                        if speed <= 1e-8:
                            vx = vy = 0.  # A hover, fold or vertical climb holds XY.
                        else:
                            tx, ty = dx/speed, dy/speed
                            along, lateral = tx*ex+ty*ey, tx*ey-ty*ex
                            turn += limit(3.5*atan2(2.5*lateral,max(.15,speed)), 1.)
                            forward = min(self.cfg.air_speed, max(0., speed+2.5*along))
                            # World velocity follows the rotating vehicle frame.
                            # Use the mean heading over this integration step.
                            heading = self.yaw + .5*limit(turn,self.cfg.air_yaw_rate)*dt
                            vx, vy = forward*cos(heading), forward*sin(heading)
                    self._air(vx, vy, (b.z-a.z)/duration + 2.5*(ref.z-self.z), turn, dt)
                    self.base_vz = self.vz
                self.clock += dt
                if b.t - self.clock <= 1e-9:
                    self.index += 1
                    self.clock = b.t
            if commit is not None and not commit(dt):
                return False
            seconds -= dt
        return True

    @staticmethod
    def _interpolate(a, b, u):
        return Sample(a.x+(b.x-a.x)*u, a.y+(b.y-a.y)*u, a.z+(b.z-a.z)*u,
                      wrap(a.yaw + wrap(b.yaw-a.yaw)*u), a.alpha+(b.alpha-a.alpha)*u,
                      b.mode, a.t+(b.t-a.t)*u)

    def _ground(self, velocity, yaw_rate, dt):
        if self.cfg.forward_only:
            velocity = max(0., velocity)
        half_width = 0.5*self.cfg.track_width
        left = velocity - yaw_rate*half_width
        right = velocity + yaw_rate*half_width
        scale = max(1.0, abs(left)/self.cfg.track_speed, abs(right)/self.cfg.track_speed)
        self.left = approach(self.left, left/scale, self.cfg.track_accel*dt)
        self.right = approach(self.right, right/scale, self.cfg.track_accel*dt)
        speed = 0.5*(self.left+self.right)
        self.omega = (self.right-self.left)/self.cfg.track_width
        # Exact constant-twist integration about the track midpoint.
        half_turn = 0.5*self.omega*dt
        sinc = sin(half_turn)/half_turn if abs(half_turn) > 1e-8 else 1.0
        self.x += speed*dt*sinc*cos(self.yaw+half_turn)
        self.y += speed*dt*sinc*sin(self.yaw+half_turn)
        self.yaw = wrap(self.yaw + 2.0*half_turn)
        self.vx, self.vy, self.vz = speed*cos(self.yaw), speed*sin(self.yaw), 0.0

    def _air(self, vx, vy, vz, yaw_rate, dt):
        self.left = approach(self.left, 0.0, self.cfg.track_accel*dt)
        self.right = approach(self.right, 0.0, self.cfg.track_accel*dt)
        scale = max(1.0, hypot(vx, vy)/self.cfg.air_speed)
        self.vx, self.vy = vx/scale, vy/scale
        self.vz = limit(vz, self.cfg.climb_speed)
        self.omega = limit(yaw_rate, getattr(self.cfg, "air_yaw_rate", 1.0))
        self.x += self.vx*dt
        self.y += self.vy*dt
        self.z = max(0.0, self.z+self.vz*dt)
        self.yaw = wrap(self.yaw+self.omega*dt)

    def _finish(self, dt):
        final = self.path[-1]
        self.reference = final
        self.mode = final.mode
        previous_alpha = self.alpha
        self.alpha = approach(self.alpha, final.alpha, self.cfg.morph_rate*dt)
        dx, dy = final.x-self.x, final.y-self.y
        distance = hypot(dx, dy)
        yaw_error = wrap(final.yaw-self.yaw)
        if self.cfg.forward_only:
            # Stop at the end of the certified sweep. The next camera plan
            # starts at measured odometry and can safely resolve residual XY
            # error. A new point turn here would have no visibility check.
            yaw_rate = 3.*yaw_error if abs(yaw_error) > .004 else 0.
            if final.mode in ('GROUND', 'MORPH_GROUND'):
                self._ground(0., yaw_rate, dt)
                self.base_vz = 0.
            else:
                dz = final.z - self.z
                vz = 2.5*dz if abs(dz) > .001 else 0.
                self._air(0., 0., vz, yaw_rate, dt)
                self.base_vz = self.vz
            self.alpha_rate = (self.alpha-previous_alpha)/dt
            if (abs(yaw_error) <= .004 and abs(final.z-self.z) <= .001
                    and self.vz == 0. and abs(self.alpha-final.alpha) < 1e-8
                    and max(abs(self.left), abs(self.right)) < 1e-10):
                self.running = False
            return
        if distance > 0.003:
            bearing = wrap(atan2(dy, dx)-self.yaw)
            sign = 1.0 if abs(bearing) <= pi/2 else -1.0
            if sign < 0:
                bearing = wrap(bearing + pi)
            speed = sign*min(0.10, 2.0*distance)*max(0.0, cos(bearing))**2
            yaw_rate = 3.0*bearing
        else:
            speed = 0.0
            yaw_rate = 3.0*wrap(final.yaw-self.yaw)
            if abs(wrap(final.yaw-self.yaw)) < 0.004:
                yaw_rate = 0.0
        self._ground(speed, yaw_rate, dt)
        self.base_vz = 0.0
        if (distance <= 0.003 and abs(wrap(final.yaw-self.yaw)) < 0.004
                and abs(self.alpha-final.alpha) < 1e-8
                and max(abs(self.left), abs(self.right)) < 1e-10):
            self.running = False
