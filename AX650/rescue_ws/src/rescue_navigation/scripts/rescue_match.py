#!/usr/bin/env python3
"""Single owner of mission/cmd_vel. Nav2, GC and the MCU never drive in parallel."""
import json
import math
from pathlib import Path
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, Vector3Stamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String, UInt8, UInt16
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from gc_rescue.core import Frame, valid_box
from gc_rescue.protocol import GRIP, ROTATE_MDEG
from gc_robot_control.mission_node import McuActionPort
from field_motion import (ZERO, bay_clearance, clip, enters_bay, destination, follow, heading, limit_xy,
                          observation, obstacle_cells, obstructed, wrap)
from gc_link import Pickup, read_entry


def planar(position, q):
    return (position.x, position.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z)))


class Match(Node):
    def __init__(self):
        super().__init__('rescue_match')
        self.cfg = {}
        for key in ('point_A', 'point_B', 'point_C', 'point_D', 'loaded_bounds',
                    'observation_radius', 'max_speed', 'max_wz', 'yaw_kp', 'yaw_tolerance',
                    'yaw_gate', 'point_tolerance', 'lookahead', 'acceleration', 'entry_speed',
                    'bay_margin', 'entry_max_travel', 'reverse_distance', 'match_seconds'):
            self.cfg[key] = self.declare_parameter(key, [0.0] if key in ('point_A', 'point_B', 'point_C', 'point_D')
                                                   or key == 'loaded_bounds' else 0.0).value
        cfg = self.cfg
        for key, val in cfg.items():
            if key.startswith('point_') and key != 'point_tolerance':
                if len(val) != 2 or not all(abs(x) < 1.5 for x in val):
                    raise ValueError(key)
            elif key == 'loaded_bounds':
                if len(val) != 3 or not all(0 < x < 1 for x in val):
                    raise ValueError(key)
            elif not (0 < val < math.inf):
                raise ValueError(key)
        self.body = self.declare_parameter('body_bounds', [.154, .130, .128]).value
        if len(self.body) != 3 or min(self.body) <= 0:
            raise ValueError('body_bounds must enclose base_link')
        self.loaded = [max(a, b) for a, b in zip(self.body, cfg['loaded_bounds'])]
        self.gc = yaml.safe_load(Path(self.declare_parameter('gc_config', '').value)
                                 .read_text(encoding='utf-8'))['mission']
        vision_path = self.declare_parameter('vision_config', '/root/GC/config/vision.yaml').value
        vision = yaml.safe_load(Path(vision_path).read_text(encoding='utf-8'))
        self.gc['grasp_roi_px'] = vision.get('grasp_roi_px')
        self.gc['tracking'] = vision.get('tracking', {})
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.velocity = self.create_publisher(Twist, 'mission/cmd_vel', 1)
        self.phase = self.create_publisher(UInt8, 'mission/phase', 1)
        self.mcu = McuActionPort(self)
        self.controller = self.action_token = None
        self.context_pub = self.create_publisher(String, 'mission/context', 1)
        self.create_subscription(UInt16, 'chassis/feedback', self.on_feedback, 1)
        self.create_subscription(UInt8, 'chassis/start_event', self.on_start, 1)
        self.create_subscription(Vector3Stamped, 'imu/euler', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, 'local_costmap/costmap', self.on_grid, 1)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_pose, qos_profile_sensor_data)
        self.create_subscription(Twist, 'cmd_vel', self.on_nav, 1)
        self.create_subscription(Bool, 'gc/vision/ready', lambda m: self.ready('camera', m), 1)
        self.create_subscription(String, 'gc/vision/observations', self.on_frame, 1)
        self.create_subscription(String, 'gc/vision/entry', self.on_entry, 1)
        self.create_subscription(Bool, 'mission/stop', self.on_stop, 1)
        self.state = 'WAIT'
        self.reason = ''
        self.zone = self.team = 0
        self.localized = False
        self.feedback = self.flags = 0
        self.times = {}
        self.trip, self.slot = 1, ''
        self.first_done = False
        self.frame = self.entry = self.pickup = None
        self.pending = self.goal = None
        self.goal_done = False
        self.path = []
        self.last_plan = self.last_report = float('-inf')
        self.nav_cmd = self.output = ZERO
        self.last_tick = self.changed = time.monotonic()
        self.create_timer(0.04, self.tick)

    def ready(self, source, msg):
        self.times[source] = time.monotonic() if msg.data else float('-inf')

    def on_scan(self, m):
        if m.ranges and m.angle_increment > 0:
            self.times['scan'] = time.monotonic()

    def on_imu(self, m):
        if math.isfinite(m.vector.z):
            self.yaw = m.vector.z
            self.times['imu'] = time.monotonic()

    def on_odom(self, m):
        p = m.pose.pose
        self.odom = planar(p.position, p.orientation)
        self.times['odom'] = time.monotonic()

    def on_grid(self, m):
        if m.header.frame_id == 'odom' and m.info.resolution > 0 and len(m.data) == m.info.width*m.info.height:
            self.grid = m
            self.cells = obstacle_cells(m)
            self.times['costmap'] = time.monotonic()

    def on_pose(self, m):
        if self.zone and m.header.frame_id == 'map':
            self.localized = True

    def on_feedback(self, m):
        self.times['chassis'] = time.monotonic()
        self.flags, self.feedback = divmod(m.data, 256)
        zone = (self.feedback >> 3) & 7
        team = 1 + ((self.feedback >> 6) & 1)
        if not self.feedback & 128 or not 1 <= zone <= 4:
            zone = team = 0
        if (zone, team) != (self.zone, self.team):
            if self.state not in ('WAIT', 'READY', 'END'):
                self.end('STM32 reset or selection changed')
                return
            self.zone, self.team = zone, team
            self.localized = False

    def on_start(self, m):
        if self.state != 'READY' or m.data != self.zone*16 + self.team:
            return
        now = time.monotonic()
        if self.blocker(now) or not self.feedback & 1:
            self.end('not ready at start')
            return
        self.started = now
        self.reference = self.yaw
        self.change('LOWER', now)
        self.phase.publish(UInt8(data=2))

    def on_stop(self, m):
        if m.data:
            self.end('operator stop')

    def on_nav(self, m):
        if self.state == 'OBSERVE' and self.goal is not None and not self.goal_done:
            self.nav_cmd = (m.linear.x, m.linear.y, m.angular.z)
            self.times['nav'] = time.monotonic()

    def on_frame(self, m):
        try:
            raw = json.loads(m.data)
            self.frame = Frame.from_dict(raw, raw['camera_size'])
            if 'entry' in raw:
                self.receive_entry(raw['entry'])
        except (KeyError, ValueError, TypeError) as exc:
            self.frame = None
            self.get_logger().warning(f'Invalid GC frame: {exc}', throttle_duration_sec=2.0)

    def on_entry(self, m):
        try:
            self.receive_entry(json.loads(m.data))
        except (ValueError, TypeError) as exc:
            self.entry = None
            self.get_logger().warning(f'Invalid GC entry: {exc}', throttle_duration_sec=2.0)

    def receive_entry(self, raw):
        if self.state == 'ENTRY' and isinstance(raw, dict):
            entry = read_entry(raw, self.trip, self.slot)
            if entry is not None:
                self.entry = entry
                self.times['entry'] = time.monotonic()

    def blocker(self, now):
        if not self.zone:
            return 'waiting for zone and team'
        if self.flags & 5:
            return 'RC active or encoder error'
        for key, timeout in [('chassis', .3), ('imu', .4), ('scan', .5), ('odom', .5),
                             ('costmap', .8), ('camera', 1.5)]:
            if now - self.times.get(key, -math.inf) > timeout:
                return 'missing ' + key
        if not self.localized:
            return 'waiting for AMCL'
        try:
            tf = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except TransformException:
            return 'waiting for map -> base_link'
        if (self.get_clock().now() - rclpy.time.Time.from_msg(tf.header.stamp)).nanoseconds > 1e9:
            return 'stale localization'
        self.pose = planar(tf.transform.translation, tf.transform.rotation)
        if self.state in ('WAIT', 'READY'):
            # Square field symmetry can otherwise make a wrong corner look localized.
            x0 = -1.35 if self.zone <= 2 else 1.35
            y0 = -1.35 if self.zone in (1, 3) else 1.35
            expected = math.pi if self.team == 1 else 0.0
            if math.dist(self.pose[:2], (x0, y0)) > .30 or abs(wrap(expected - self.pose[2])) > .35:
                return 'check AMCL start corner and heading'
        if not self.nav.server_is_ready() or not self.planner.server_is_ready():
            return 'waiting for Nav2'
        if self.frame is None or self.frame.quality != 'OK' or not 0 <= now-self.frame.at <= self.gc['frame_timeout_s']:
            return 'no fresh GC observations'
        if self.state in ('WAIT', 'READY'):
            if not self.feedback & 1:
                return 'wheels not stopped'
            if not self.mcu.client.server_is_ready():
                return 'waiting for chassis action server'
            if not self.flags & 0x08:
                return 'waiting for STM32 IMU'
            for key in ('hik_camera_verified', 'material_colors_verified',
                        'camera_geometry_verified', 'mechanism_verified', 'delivery_result_verified'):
                if not self.gc['arming'].get(key):
                    return 'GC calibration required: ' + key
            scale = self.gc['pixel_to_deg']
            if not scale or scale <= 0:
                return 'GC pixel_to_deg missing'
            if not valid_box(self.gc['grasp_roi_px'], (self.frame.width, self.frame.height)):
                return 'GC calibration required: grasp_roi_px'
        return ''

    def change(self, state, now):
        self.state, self.changed = state, now
        self.last_report = float('-inf')
        self.nav_cmd = ZERO
        self.entry = None
        self.get_logger().info(f'Trip {self.trip} {state} {self.slot}')

    def end(self, reason):
        if self.state == 'END':
            return
        self.reason = reason
        self.change('END', time.monotonic())
        self.velocity.publish(Twist())
        self.phase.publish(UInt8(data=3))
        if self.goal is not None:
            self.goal.cancel_goal_async()
        self.get_logger().warning('Stopped: ' + reason)

    def send_goal(self, now):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        x, y, yaw = self.target
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        if self.state == 'OBSERVE':
            self.pending = self.nav.send_goal_async(NavigateToPose.Goal(pose=pose))
        else:
            self.pending = self.planner.send_goal_async(ComputePathToPose.Goal(goal=pose))
        self.last_plan = now
        self.goal_done = False
        self.pending.add_done_callback(self.accepted)

    def accepted(self, future):
        self.pending = None
        if future.exception() or not future.result().accepted:
            self.end('Nav2 rejected goal')
            return
        handle = future.result()
        if self.state == 'END':
            handle.cancel_goal_async()
            return
        self.goal = handle
        handle.get_result_async().add_done_callback(self.finished)

    def finished(self, future):
        self.goal = None
        if self.state == 'END':
            return
        if future.exception() or future.result().status != GoalStatus.STATUS_SUCCEEDED:
            self.end('Nav2 goal failed or cancelled')
            return
        if self.state == 'CARRY':
            path = future.result().result.path
            if path.header.frame_id != 'map' or not path.poses:
                self.end('empty or invalid path')
                return
            self.path = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        self.goal_done = True
        self.nav_cmd = ZERO

    def begin_pickup(self, now):
        self.pickup = Pickup(self.gc, self.team, self.zone, self.trip, self.first_done,
                             lambda e: self.get_logger().info('GC ' + e['phase'])
                             if e['event'] == 'state' else None, self.mcu)
        self.controller = self.pickup.controller
        self.change('PICKUP', now)

    def action_done(self, command, value, now):
        if self.action_token is None:
            try:
                self.action_token = self.mcu.request(command, value, now)
            except RuntimeError as exc:
                self.end(str(exc))
            return False
        status = self.mcu.status(self.action_token)
        if status.startswith('FAILED'):
            self.end(self.mcu.error or status)
        if status != 'DONE':
            return False
        self.action_token = None
        return True

    def advance(self, now, dt):
        cfg = self.cfg
        age = now - self.changed
        stopped = bool(self.feedback & 1) and age >= 0.16 and self.output == ZERO
        err = wrap(self.reference - self.yaw)
        wz = heading(self.reference, self.yaw, cfg)
        aligned = abs(err) <= cfg['yaw_tolerance']
        if self.state in ('LOWER', 'LIFT'):
            lower = self.state == 'LOWER'
            if stopped and self.action_done(GRIP, int(lower), now):
                if lower:
                    self.target = observation(self.zone, cfg['observation_radius'])
                    self.change('OBSERVE', now)
                    self.send_goal(now)
                elif self.cargo == 'A':
                    self.pickup.begin_green_check(now)
                    self.change('FIRST_GREEN_CHECK', now)
                else:
                    self.reverse_start = self.odom
                    self.change('REVERSE', now)
        elif self.state == 'OBSERVE':
            if not self.goal_done:
                if now - self.times.get('nav', -math.inf) <= 0.18:
                    return self.nav_cmd
            elif stopped:
                self.begin_pickup(now)
        elif self.state == 'PICKUP':
            p = self.pickup
            cmd = p.step(self.frame, now, self.odom, self.yaw, self.feedback)
            if p.error:
                self.end(p.error)
            elif p.cargo:
                self.cargo = p.cargo
                self.slot, self.target = destination(self.team, p.cargo, cfg)
                self.change('PICKUP_STOP', now)
            else:
                return cmd
        elif self.state == 'PICKUP_STOP':
            if stopped:
                self.change('RESTORE', now)
        elif self.state == 'RESTORE':
            # IMU reference is absolute. STM32 takes a relative signed turn.
            if self.action_token is not None or (stopped and not aligned):
                if self.action_done(ROTATE_MDEG, round(math.degrees(err) * 1000), now):
                    self.changed = now  # allow a fresh JY901P sample before checking residual yaw
            elif stopped:
                self.path = []
                self.change('CARRY', now)
                self.send_goal(now)
        elif self.state == 'CARRY':
            distance = math.dist(self.pose[:2], self.target[:2])
            if distance <= cfg['point_tolerance']:
                if not aligned:
                    return 0.0, 0.0, wz
                if stopped and self.goal_done:
                    self.entry_origin = self.odom[:2]
                    self.change('ENTRY', now)
            else:
                if self.goal_done and now - self.last_plan >= 0.5:
                    self.send_goal(now)
                if self.path and now - self.last_plan < 1.0:
                    return follow(self.path, self.pose, self.target, err, self.output, dt, cfg)
        elif self.state == 'ENTRY':
            if not self.entry or now - self.times['entry'] > 0.2:
                if now - max(self.changed, self.times.get('entry', -math.inf)) > 2:
                    self.end('no entrance feedback from GC')
                return ZERO
            inside, vx, vy = self.entry
            if inside:
                self.change('DROP_STOP', now)
            elif math.dist(self.entry_origin, self.odom[:2]) >= cfg['entry_max_travel']:
                self.end('entry distance reached without full delivery confirmation')
            elif not aligned:
                return 0.0, 0.0, wz
            else:
                # Slow down as the rigid chassis nears either ramp. Only the rod extends past it.
                remaining = bay_clearance(self.pose, self.body) - cfg['bay_margin']
                vx = max(0.0, min(vx, 1.5 * remaining))
                return (*limit_xy(vx, vy, cfg['entry_speed']), wz)
        elif self.state == 'DROP_STOP':
            if stopped:
                self.change('LIFT', now)
        elif self.state == 'FIRST_GREEN_CHECK':
            confirmed = self.pickup.check_green(self.frame, now)
            if confirmed is not None:
                self.first_done = confirmed
                if not confirmed:
                    self.get_logger().warning('Green delivery unconfirmed, retry A on next trip')
                self.reverse_start = self.odom
                self.change('REVERSE', now)
        elif self.state == 'REVERSE':
            x, y, angle = self.reverse_start
            moved = (x-self.odom[0])*math.cos(angle) + (y-self.odom[1])*math.sin(angle)
            remaining = cfg['reverse_distance'] - moved
            if remaining <= 0.01:
                if stopped:
                    self.trip += 1
                    self.slot = ''
                    self.begin_pickup(now)
            elif age > 8:
                self.end('retreat timeout')
            else:
                speed = min(cfg['entry_speed'], remaining * 2) if aligned else 0.0
                return -speed, 0.0, wz
        return ZERO

    def tick(self):
        now = time.monotonic()
        dt, self.last_tick = min(now - self.last_tick, .1), now
        cmd = ZERO
        if self.state != 'END':
            reason = self.blocker(now)
            if self.state in ('WAIT', 'READY'):
                state = 'WAIT' if reason else 'READY'
                if self.reason != reason or self.state != state:
                    self.reason = reason
                    self.change(state, now)
                    if reason:
                        self.get_logger().info(reason)
            elif reason:
                self.end(reason)
            elif now - self.started >= self.cfg['match_seconds']:
                self.end('match time elapsed')
            else:
                cmd = self.advance(now, dt)
                if not all(math.isfinite(v) for v in cmd):
                    self.end('invalid velocity')
                    cmd = ZERO
                elif cmd != ZERO:
                    cmd = (*limit_xy(cmd[0], cmd[1], self.cfg['max_speed']),
                           clip(cmd[2], self.cfg['max_wz']))
                # A 0x05 rotation is autonomous, so its Twist stays zero. Use the
                # MCU's rotational speed limit for the same swept-footprint checks.
                action = self.mcu.active_request
                turning = (action and action[0] == ROTATE_MDEG and
                           self.mcu.status(self.mcu.active_token) in
                           ('WAITING_FOR_ACK', 'ACKNOWLEDGED', 'SENT', 'STARTED'))
                if cmd != ZERO or turning:
                    motion = (0., 0., math.copysign(.60, action[1])) if turning else cmd
                    # Nav2 checks OBSERVE. During docking the rod and cargo can cross
                    # the virtual lip, while the chassis is checked in every mode.
                    bounds = self.body if self.state in ('ENTRY', 'REVERSE', 'OBSERVE') else self.loaded
                    blocked = ''
                    if enters_bay(self.pose, motion, bounds, self.cfg['acceleration'], self.cfg['bay_margin']):
                        blocked = 'Bay clearance reached'
                    elif self.state != 'OBSERVE' and obstructed(
                            self.grid, self.cells, self.odom, motion, bounds, self.cfg['acceleration']):
                        blocked = 'Projected path blocked'
                    if blocked:
                        cmd = ZERO
                        if turning:
                            self.end(blocked)  # phase END interrupts autonomous turns
                        else:
                            self.get_logger().warning(blocked, throttle_duration_sec=2.0)
        phase = {'WAIT': 0, 'READY': 1, 'END': 3}.get(self.state, 2)
        self.phase.publish(UInt8(data=phase))
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = map(float, cmd)
        self.velocity.publish(msg)
        self.output = cmd
        if now - self.last_report >= 0.2:
            self.last_report = now
            self.context_pub.publish(String(data=json.dumps({
                'phase': self.state, 'reason': self.reason, 'trip': self.trip, 'zone': self.zone,
                'team': self.team, 'slot': self.slot, 'first_done': self.first_done,
                'pickup': self.pickup.controller.phase if self.state == 'PICKUP' else '',
                'action': self.mcu.active_request, 'action_status': self.mcu.status(self.mcu.active_token),
                'action_error': self.mcu.error,
            })))


def main():
    rclpy.init()
    node = Match()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.end('shutdown')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
