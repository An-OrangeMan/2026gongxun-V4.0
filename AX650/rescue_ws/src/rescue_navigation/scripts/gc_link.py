"""I/O adapter for the GC pickup controller. GC remains the owner of visual decisions."""
import math
from gc_rescue.chassis import VISION
from gc_rescue.core import Tracker
from gc_rescue.mission import MissionController
from gc_rescue.protocol import ROTATE_MDEG
from field_motion import ZERO, clip, wrap


class Motion:
    """Match turns use the MCU action. Odometry measures short linear moves."""
    status = ''
    active = False
    angle_tolerance = math.radians(.35)
    timeout_s = 6.0

    def __init__(self, actions=None):
        self.actions = actions

    def request(self, kind, value, task_id):
        self.kind = kind
        if kind == 'ROTATE_DEG' and self.actions is not None:
            self.token = self.actions.request(ROTATE_MDEG, round(value * 1000), self.now)
            self.active, self.status = True, 'ACTIVE'
            return self.token
        self.value = math.radians(value) if kind == 'ROTATE_DEG' else value
        self.start = self.pose
        self.started = self.now
        self.active, self.status = True, 'ACTIVE'
        return task_id

    def step(self, stopped):
        if self.kind == 'ROTATE_DEG' and self.actions is not None:
            self.status = self.actions.status(self.token)
            self.active = self.status != 'DONE' and not self.status.startswith('FAILED')
            return ZERO
        x, y, yaw, _ = self.pose
        x0, y0, yaw0, forward = self.start
        if self.kind == 'ROTATE_DEG':
            error = wrap(yaw0 + self.value - yaw)
            done = abs(error) < self.angle_tolerance
            cmd = (0.0, 0.0, clip(3 * error, 0.35))
        else:
            error = self.value - ((x-x0)*math.cos(forward) + (y-y0)*math.sin(forward))
            done = abs(error) < 0.008
            cmd = (clip(2 * error, 0.08), 0.0, clip(2 * wrap(yaw0-yaw), 0.35))
        if self.now - self.started > self.timeout_s:
            self.active, self.status = False, 'FAILED_TIMEOUT'
            return ZERO
        if done:
            if stopped:
                self.active, self.status = False, 'DONE'
            return ZERO
        return cmd


class Pickup:
    """Connect the GC vision steps to G's motion and gripper commands."""
    def __init__(self, cfg, team, zone, trip, first_done, log, actions):
        self.mode = VISION
        self.cmd = ZERO
        self.motion = Motion(actions)
        tracking = cfg.get('tracking', {})
        self.tracker = Tracker(confirm_frames=cfg['confirm_frames'],
                               gate_px=tracking.get('gate_px', 55),
                               smoothing_alpha=tracking.get('smoothing_alpha', .45))
        # GC reads this namespace on pickup completion. Navigation owns all four poses.
        self.controller = MissionController({**cfg, 'navigation': {}}, actions, self,
                                            self.motion, None, log=log)
        c = self.controller
        c.tracker = self.tracker
        c.on_match_data('red' if team == 1 else 'blue', zone, start=True)
        c.task_id = trip
        c.first_done = first_done
        c._transition('00', 'SEARCH', 0)
        self.error = ''
        self.cargo = None

    def command(self, source, twist, now):
        # GC _scan uses positive for 'right'. ROS and STM32 use positive CCW.
        self.cmd = twist.linear_x, twist.linear_y, -twist.angular_z

    def request_mode(self, mode, now, **unused):
        self.cmd = ZERO
        return True, 'STOPPING'

    def step(self, frame, now, odom, yaw, feedback):
        c = self.controller
        c.now = self.motion.now = now
        self.motion.pose = odom[0], odom[1], yaw, odom[2]
        self.stopped = bool(feedback & 1)
        if c.mode_request and self.stopped:
            c.on_mode_result(c.mode_request, True, True)
        # One sample goes through GC's freshness gate exactly once.
        if c._fresh_frame(frame, now):
            self.tracker.update(frame)
            if c.search_started_at == 0:
                c.search_started_at = now
            if c.phase.startswith('OBSTACLE_'):
                c._obstacle_recovery(now)
            elif c._obstacle(frame) and c.phase != 'CLOSE':
                c._begin_obstacle_recovery(now)
            else:
                c._vision_step(frame, now)
        if c.phase == 'TO_NAV_STOP':
            self.cargo = c.task['mode']
            return ZERO
        if c.phase in ('SAFE_HOLD', 'FAULT_HOLD'):
            self.error = self.motion.actions.error or c.reason or 'GC pickup stopped'
            return ZERO
        if self.motion.active:
            return self.motion.step(self.stopped)
        return self.cmd if self.mode == VISION else ZERO

    def begin_green_check(self, now):
        # G has confirmed entry and lift. GC evaluates only post-lift observations.
        c = self.controller
        self.tracker.clear()
        c.frame = None
        c._transition('03', 'FIRST_GREEN_CHECK', now)

    def check_green(self, frame, now):
        c = self.controller
        if frame.at > c._last_transition_at and c._fresh_frame(frame, now):
            self.tracker.update(frame)
        c._navigation_step(now)
        if c.phase == 'RETURN_MODE':
            return c.placement_confirmed
        return None


def read_entry(data, trip, slot):
    """The vision owner supplies a complete atomic, task-bound entrance observation."""
    if data.get('trip') != trip or data.get('slot') != slot:
        return None
    inside = data.get('inside')
    vx, vy = data.get('vx'), data.get('vy')
    if type(inside) is not bool or not all(type(v) in (int, float) and math.isfinite(v)
                                           for v in (vx, vy)):
        raise ValueError('entry requires inside, vx and vy')
    return inside, vx, vy
