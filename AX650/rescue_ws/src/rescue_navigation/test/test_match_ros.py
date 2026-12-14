"""ROS 2 Humble tests on an isolated domain, with a socket pair instead of a serial device."""
import math
import os
from pathlib import Path
import socket
import struct
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch
import time

import rclpy
from std_msgs.msg import UInt8, UInt16
from geometry_msgs.msg import Twist
from gc_rescue.core import Frame, Detection
from gc_rescue.protocol import GRIP, ROTATE_MDEG
from gc_robot_control.mission_node import McuActionPort
from gc_rescue.docking import DockingController

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from chassis_serial import ChassisSerial, encode_frame
from rescue_match import Match
from field_motion import ZERO


def setUpModule():
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '119':
        raise unittest.SkipTest('use an isolated ROS domain 119')
    rclpy.init(args=['--ros-args', '--params-file', str(ROOT/'config/match.yaml'),
                     '-p', 'gc_config:=' + os.getenv('TEST_GC_CONFIG','/root/GC/config/mission.yaml'),
                     '-p', 'vision_config:=' + os.getenv('TEST_VISION_CONFIG','/root/GC/config/vision.yaml'),
                     '-p', 'match:=true', '-p', 'arena_start_pose:=true',
                     '-r', 'mission/cmd_vel:=test/cmd', '-r', 'mission/grip:=test/grip',
                     '-r', 'mission/phase:=test/phase', '-r', 'initialpose:=test/pose'])


def tearDownModule():
    rclpy.shutdown()


class Integration(unittest.TestCase):
    def test_readiness_preserves_chassis_action_and_stm32_imu_gates(self):
        from geometry_msgs.msg import TransformStamped
        m = Match()
        self.addCleanup(m.destroy_node)
        now = time.monotonic()
        m.on_feedback(UInt16(data=0xa89))
        m.times.update({k: now for k in ('imu', 'scan', 'odom', 'costmap', 'camera')})
        m.localized = True
        tf = TransformStamped()
        tf.header.stamp = m.get_clock().now().to_msg()
        tf.transform.translation.x = tf.transform.translation.y = -1.35
        tf.transform.rotation.z, tf.transform.rotation.w = 1., 0.
        m.tf.lookup_transform = Mock(return_value=tf)
        m.nav.server_is_ready = m.planner.server_is_ready = Mock(return_value=True)
        m.frame = Frame(1, now, width=640, height=480)
        m.expected_image_size = [640, 480]
        m.gc.update(grasp_roi_px=[270, 250, 100, 100], pixel_to_deg=.1,
                    arming={key: True for key in (
                        'hik_camera_verified', 'material_colors_verified',
                        'camera_geometry_verified', 'mechanism_verified',
                        'docking_geometry_verified', 'navigation_goals_verified')})
        m.mcu.client.server_is_ready = Mock(return_value=False)
        self.assertEqual(m.blocker(now), 'waiting for chassis action server')
        m.mcu.client.server_is_ready.return_value = True
        m.flags &= ~0x08
        self.assertEqual(m.blocker(now), 'waiting for STM32 IMU')
        m.flags |= 0x08
        self.assertEqual(m.blocker(now), '')
        m.gc['arming']['docking_geometry_verified'] = False
        self.assertEqual(m.blocker(now), 'GC calibration required: docking_geometry_verified')

    def test_camera_launch_options(self):
        from launch import LaunchContext
        from launch.actions import DeclareLaunchArgument
        import runpy
        launch = runpy.run_path(str(ROOT/'launch/match.launch.py'))
        context = LaunchContext()
        for action in launch['generate_launch_description']().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        for gc, camera, names in [('true', 'true', ['gc_hik_camera', 'gc_vision']),
                                  ('true', 'false', ['gc_vision']), ('false', 'true', [])]:
            context.launch_configurations.update(start_gc=gc, start_camera=camera)
            with patch.dict(launch['launch_match'].__globals__, {'Node': lambda **kw: kw}):
                nodes = launch['launch_match'](context)[1:]
            self.assertEqual([n['executable'] for n in nodes], names + ['rescue_match'])
            if gc == 'true':
                self.assertEqual(nodes[-2]['parameters'][0]['vision_config'],
                                 nodes[-1]['parameters'][1]['vision_config'])

    def test_arena_layers(self):
        from launch import LaunchContext
        from nav2_common.launch import RewrittenYaml
        import runpy
        import yaml
        layers = runpy.run_path(str(ROOT/'launch/bringup.launch.py'))['ARENA_LAYERS']
        path = RewrittenYaml(source_file=str(ROOT/'config/nav2.yaml'),
                             param_rewrites=layers, convert_types=True).perform(LaunchContext())
        cfg = yaml.safe_load(Path(path).read_text())
        for name in ('local_costmap', 'global_costmap'):
            params = cfg[name][name]['ros__parameters']
            self.assertIn('static_layer', params['plugins'])
            self.assertIn('obstacle_layer', params['plugins'])
            self.assertTrue(params['static_layer'].get('enabled', True))
            self.assertEqual(params['static_layer']['map_topic'], '/arena/navigation_map')
        self.assertNotIn('map_topic', cfg['amcl']['ros__parameters'])

    def test_serial(self):
        s = ChassisSerial()
        self.addCleanup(s.destroy_node)
        s.start = Mock()
        s.feedback = Mock()
        s.initial_pose = Mock()
        s.initial_pose.get_subscription_count.return_value = 1
        with self.socket_pair() as host:
            fd = host.fileno()
            status = encode_frame(0x81, bytes([2, 0x89]))
            select = encode_frame(0x83, bytes([1,1]))
            event = encode_frame(0x84, bytes([1,1]))
            now = time.monotonic()
            self.mcu.sendall(status[:-1] + b'\xFF' + status[:2])
            s.read_frames(fd, now)
            self.assertIsNone(s.selection)
            self.mcu.sendall(status[2:] + select + event)
            s.exchange(fd)
            self.assertEqual(s.selection, (1,1))
            self.assertEqual(s.feedback.publish.call_args.args[0].data, 0x289)
            s.start.publish.assert_not_called()
            s.initial_pose.publish.assert_called_once()
            self.assertEqual(self.mcu.recv(100), encode_frame(4, b'\x00'))
            s.update_phase(UInt8(data=1))
            self.mcu.sendall(event)
            s.exchange(fd)
            self.assertEqual(s.start.publish.call_args.args[0].data, 17)
            self.assertEqual(self.mcu.recv(100), encode_frame(4, b'\x01'))
            s.update_phase(UInt8(data=2))
            s.update_grip(UInt8(data=0))
            m = Twist()
            m.linear.x, m.linear.y, m.angular.z = .30, -.40, -.10
            s.receive_velocity(m)
            s.exchange(fd)
            self.assertEqual(self.mcu.recv(100), encode_frame(4, b'\x02') +
                             encode_frame(3,b'\x00') + encode_frame(1,struct.pack('<hhh',300,-400,-100)))
            s.last_command_time -= 1.
            s.exchange(fd)
            self.assertTrue(self.mcu.recv(100).endswith(encode_frame(2)))

    def socket_pair(self):
        host, self.mcu = socket.socketpair()
        self.addCleanup(self.mcu.close)
        host.setblocking(False)
        self.mcu.settimeout(1)
        return host

    def delivery_fixture(self, mode='A'):
        m = Match()
        self.addCleanup(m.destroy_node)
        m.velocity = Mock()
        m.phase = Mock()
        m.grip = Mock()
        m.entry_arrived_pub = Mock()
        m.cargo_pub = Mock()
        m.docking = Mock(phase='ALIGN', reason='', configured=True)
        m.docking.step.return_value = ZERO
        m.yaw = m.reference = 0.0
        m.odom = ZERO
        m.output = ZERO
        m.feedback = 5  # stopped + closed target; no external result publisher
        m.times['chassis'] = 10.
        m.team = m.zone = 1
        m.pose = (-.9, 0., math.pi)
        m.cargo = mode
        m.slot = 'A' if mode != 'C' else 'B'
        m.cargo_task = {'id': 1}
        m.gc['confirm_frames'] = 2
        m.delivery_tracker.confirm_frames = 2
        m.change('RELEASE', 10.)
        return m

    def open_and_confirm(self, m):
        m.times['chassis'] = 10.2
        m.advance(10.2, .04)
        self.assertEqual(m.grip.publish.call_args.args[0].data, 0)
        m.feedback = 3  # new, stopped + open PWM target feedback
        m.times['chassis'] = 10.4
        m.advance(10.4, .04)

    def test_arrival_is_task_bound_once_and_does_not_finish_placement(self):
        m = self.delivery_fixture('C')
        m.target = (*m.pose[:2], m.reference)
        m.change('CARRY', 10.)
        m.goal_done = False
        m.times['chassis'] = 10.3
        self.assertEqual(m.advance(10.3, .04), ZERO)
        m.entry_arrived_pub.publish.assert_not_called()
        m.goal_done = True
        m.feedback = 4  # at the entrance but wheels not reported stopped
        m.times['chassis'] = 10.4
        m.advance(10.4, .04)
        m.entry_arrived_pub.publish.assert_not_called()
        m.feedback = 5
        m.output = (.01, 0., 0.)
        m.times['chassis'] = 10.5
        m.advance(10.5, .04)
        m.entry_arrived_pub.publish.assert_not_called()
        m.output = ZERO
        m.times['chassis'] = 10.6
        m.advance(10.6, .04)
        self.assertEqual(m.state, 'DOCK_ALIGN')
        import json
        event = json.loads(m.entry_arrived_pub.publish.call_args.args[0].data)
        self.assertEqual(event, {'task_id': 1, 'side': 'right', 'mode': 'C', 'slot': 'B',
                                 'team': 'red', 'arrived': True})
        m.docking.start.assert_called_once_with('right', 1)
        m.grip.publish.assert_not_called()
        self.assertFalse(m.placement_confirmed)
        # Even a duplicate navigation callback cannot emit a second arrival for this task.
        m.enter_docking(10.7)
        m.entry_arrived_pub.publish.assert_called_once()

    def test_docking_stale_feedback_holds_and_cannot_open(self):
        m = self.delivery_fixture('B')
        m.change('DOCK_FORWARD', 10.)
        def stale_step(frame, now, stopped, feedback_fresh, feedback_at=None):
            self.assertFalse(feedback_fresh)
            self.assertFalse(stopped)
            self.assertEqual(feedback_at, 10.)
            m.docking.phase, m.docking.reason = 'HOLD', 'MCU_FEEDBACK_STALE'
            return ZERO
        m.docking.step.side_effect = stale_step
        self.assertEqual(m.advance(10.5, .04), ZERO)
        self.assertEqual((m.state, m.reason), ('DOCK_HOLD', 'MCU_FEEDBACK_STALE'))
        m.grip.publish.assert_not_called()
        self.assertFalse(m.placement_confirmed)

    def test_visual_docking_rear_stop_and_open_finish_without_external_result(self):
        m = self.delivery_fixture('B')
        m.enter_docking(10.)
        for now, phase, command, expected_state in (
                (10.2, 'ALIGN', (0., .04, 0.), 'DOCK_ALIGN'),
                (10.4, 'FORWARD', (.04, 0., 0.), 'DOCK_FORWARD'),
                (10.6, 'REAR_STOP', ZERO, 'DOCK_STOP'),
                (10.8, 'DONE', ZERO, 'DROP_STOP')):
            m.docking.phase = phase
            m.docking.step.return_value = command
            m.times['chassis'] = now
            self.assertEqual(m.advance(now, .04), command)
            self.assertEqual(m.state, expected_state)
            m.grip.publish.assert_not_called()
        # ROI3 completion still needs a stopped chassis before the release request.
        m.feedback = 4
        m.times['chassis'] = 11.
        m.advance(11., .04)
        self.assertEqual(m.state, 'DROP_STOP')
        m.grip.publish.assert_not_called()
        m.feedback = 5
        m.times['chassis'] = 11.1
        m.advance(11.1, .04)
        self.assertEqual(m.state, 'RELEASE')
        m.times['chassis'] = 11.3
        m.advance(11.3, .04)
        self.assertEqual(m.grip.publish.call_args.args[0].data, 0)
        self.assertEqual(m.state, 'RELEASE')
        m.feedback = 3
        m.times['chassis'] = 11.4
        m.advance(11.4, .04)
        self.assertEqual(m.state, 'REVERSE')
        self.assertTrue(m.placement_confirmed)
        self.assertFalse(hasattr(m, 'delivery_result'))

    def test_real_roi2_roi3_docking_and_post_stop_feedback(self):
        m = self.delivery_fixture('B')
        m.docking = DockingController({
            'roi2_px': [600, 400, 100, 100], 'roi3_px': [600, 600, 100, 60],
            'docking': {'confirm_frames': 2}})
        self.assertTrue(m.docking.configured)
        m.enter_docking(10.)
        samples = (
            (10.2, [550, 450], 500, 750, 5, 'DOCK_ALIGN'),
            (10.4, [650, 450], 500, 750, 5, 'DOCK_ALIGN'),
            (10.6, [650, 450], 500, 750, 5, 'DOCK_STOP'),
            (10.8, [650, 450], 500, 750, 5, 'DOCK_FORWARD'),
            (11.0, [650, 450], 550, 800, 4, 'DOCK_FORWARD'),
            (11.2, [650, 450], 610, 850, 4, 'DOCK_STOP'),
            (11.4, [650, 450], 610, 850, 5, 'DROP_STOP'),
        )
        for index, (now, point, rear_y, front_y, feedback, state) in enumerate(samples):
            m.feedback = feedback
            m.times['chassis'] = now
            m.frame = Frame(index+1, now, width=1440, height=1080, docking={
                'left_midpoint': point, 'right_midpoint': None,
                'purple_edges': [[500, rear_y, 900, rear_y], [500, front_y, 900, front_y]],
                'divider': [700, rear_y, 700, front_y]})
            cmd = m.advance(now, .04)
            self.assertEqual(m.state, state)
            m.grip.publish.assert_not_called()
            if index == 0:
                self.assertEqual(cmd, (0., .03, 0.))
            if index == 4:
                self.assertEqual(cmd, (.04, 0., 0.))
            if index >= 5:
                self.assertEqual(cmd, ZERO)
            m.output = cmd
        # Reaching ROI3 stops; release is issued only after a later stopped frame.
        m.times['chassis'] = 11.6
        m.advance(11.6, .04)
        self.assertEqual(m.state, 'RELEASE')
        m.times['chassis'] = 11.8
        m.advance(11.8, .04)
        self.assertEqual(m.grip.publish.call_args.args[0].data, 0)
        m.feedback = 3
        m.times['chassis'] = 12.
        m.advance(12., .04)
        self.assertEqual(m.state, 'REVERSE')
        self.assertTrue(m.placement_confirmed)

    def test_release_requires_fresh_stopped_feedback_after_open_request(self):
        m = self.delivery_fixture('B')
        m.advance(10.5, .04)  # retained stopped bit is too old
        m.grip.publish.assert_not_called()
        m.feedback = 4
        m.times['chassis'] = 10.6
        m.advance(10.6, .04)
        m.grip.publish.assert_not_called()
        m.feedback = 5
        m.times['chassis'] = 10.7
        m.advance(10.7, .04)
        m.grip.publish.assert_called_once()
        m.feedback = 3
        m.advance(10.8, .04)  # no feedback newer than the command
        self.assertEqual(m.state, 'RELEASE')
        self.assertFalse(m.placement_confirmed)
        m.times['chassis'] = 10.9
        m.advance(10.9, .04)
        self.assertEqual(m.state, 'REVERSE')
        self.assertTrue(m.placement_confirmed)

    def test_first_green_needs_release_then_new_confirmed_frames(self):
        m = self.delivery_fixture()
        self.open_and_confirm(m)
        self.assertEqual(m.state, 'FIRST_GREEN_CHECK')
        for i in range(3):
            now = 10.5 + .05*i
            m.frame = Frame(i+10, now, width=1440, height=1080,
                            detections=[Detection('ordinary', (700,200,40,40), .95)],
                            purple_regions=[(650,150,150,150)])
            m.times['chassis'] = now
            m.advance(now, .04)
            if i == 1:
                previous = m.delivery_check_frames
                m.advance(now+.01, .04)
                self.assertEqual(m.delivery_check_frames, previous)
        self.assertEqual(m.state, 'REVERSE')
        self.assertTrue(m.placement_confirmed)
        self.assertFalse(m.first_done)
        m.odom = (-.23, 0., 0.)
        m.times['chassis'] = 11.2
        m.start_pickup = Mock()
        m.advance(11.2, .04)
        self.assertTrue(m.first_done)
        self.assertEqual(m.trip, 2)
        m.start_pickup.assert_called_once()

    def test_green_outside_purple_keeps_A(self):
        m = self.delivery_fixture()
        self.open_and_confirm(m)
        m.frame = Frame(1, 10.5, width=1440, height=1080,
                        detections=[Detection('ordinary',(700,200,40,40),.95)],
                        purple_regions=[(100,100,50,50)])
        m.advance(10.5, .04)
        m.times['chassis'] = 12.1
        m.advance(12.1, .04)
        self.assertEqual(m.state, 'REVERSE')
        self.assertFalse(m.placement_confirmed)
        self.assertFalse(m.first_done)

    def test_forward_travel_limit_starts_after_sideways_alignment(self):
        m = self.delivery_fixture('B')
        m.enter_docking(10.)
        m.odom = (0., .5, 0.)
        m.times['chassis'] = 10.3
        m.advance(10.3, .04)
        self.assertIsNone(m.entry_forward_origin)
        m.docking.phase = 'FORWARD'
        m.docking.step.return_value = (.04, 0., 0.)
        m.times['chassis'] = 10.5
        m.advance(10.5, .04)
        self.assertEqual(m.entry_forward_origin, (0., .5, 0.))
        m.odom = (m.cfg['entry_max_travel'] + .02, .5, 0.)
        m.times['chassis'] = 10.7
        self.assertEqual(m.advance(10.7, .04), ZERO)
        self.assertEqual(m.state, 'END')
        self.assertFalse(m.placement_confirmed)
        m.grip.publish.assert_not_called()

    def test_hsv_observations(self):
        import cv2
        import numpy as np
        from gc_robot_control.vision_node import MaterialVision
        from sensor_msgs.msg import Image
        m, v = Match(), MaterialVision()
        v._perception_mode = 'verify_first_green'
        self.addCleanup(m.destroy_node)
        self.addCleanup(v.destroy_node)
        self.assertFalse(v.config_error)
        width, height = v.config['camera']['image_size']
        hsv = np.zeros((height, width, 3), dtype=np.uint8)
        hsv[:, :, 2] = 255
        for label, size in [('purple', 90), ('ordinary', 30)]:
            lo, hi = v.thresholds[label]
            hsv[height//2-size:height//2+size, width//2-size:width//2+size] = (
                (lo.astype(int) + hi) // 2)
        from gc_rescue.image_processing import brightness_lut
        lut = np.asarray(brightness_lut(v.config.get('image_processing')), dtype=np.int16)
        inverse = np.abs(lut[:, None] - np.arange(256)[None, :]).argmin(axis=0).astype(np.uint8)
        raw = inverse[cv2.cvtColor(hsv, cv2.COLOR_HSV2RGB)]
        image = Image(width=width, height=height, encoding='rgb8', step=3*width,
                      data=raw.tobytes())
        v.observation_pub = Mock()
        v._image(image)
        m.on_frame(v.observation_pub.publish.call_args.args[0])
        self.assertEqual(m.frame.quality, 'OK')
        self.assertTrue(m.frame.roi_visible)
        self.assertEqual(len(m.frame.purple_regions), 1)
        self.assertIn('ordinary', [d.label for d in m.frame.detections])
        self.assertEqual(m.gc['grasp_roi_px'], v.config['grasp_roi_px'])
        self.assertEqual(m.gc['tracking'], v.config['tracking'])


    def test_gc_turn_resolution_limits(self):
        from chassis_serial import MatchActions
        from gc_interfaces.action import ExecuteMcuAction
        from rclpy.action import GoalResponse
        for value in (0, 99, -99, 999, -999, 360001, -360001,
                      100, -100, 249, -466, 1000, -1000, 2490, -4660, 360000):
            with self.subTest(millidegrees=value):
                port = MatchActions.__new__(MatchActions)
                port.node = NS(phase=2, selection=(1, 1))
                port.action, port.busy = ExecuteMcuAction, False
                result = port.accept(NS(command=ROTATE_MDEG, value=value))
                valid = 1000 <= abs(value) <= 360000
                self.assertEqual(result, GoalResponse.ACCEPT if valid else GoalResponse.REJECT)
                if valid:
                    self.assertEqual(port.frame,
                                     encode_frame(5, struct.pack('<h', round(value / 100))))

    def test_gc_action_to_stm32_and_back(self):
        from rclpy.executors import SingleThreadedExecutor
        s = ChassisSerial()
        v = rclpy.create_node('test_visual_client')
        v.controller = NS(task_id=7)
        client = McuActionPort(v)
        self.addCleanup(s.destroy_node)
        self.addCleanup(v.destroy_node)
        executor = SingleThreadedExecutor()
        executor.add_node(s)
        executor.add_node(v)
        self.addCleanup(executor.shutdown)

        def until(condition):
            end = time.monotonic() + 4
            while not condition():
                self.assertLess(time.monotonic(), end, client.error)
                executor.spin_once(timeout_sec=.02)

        until(client.client.server_is_ready)
        with self.socket_pair() as host:
            def heartbeat(flags, fb=0x89):
                s.update_phase(UInt8(data=2))
                self.mcu.sendall(encode_frame(0x81, bytes([flags, fb])))
                s.phase_sent = time.monotonic()
                s.sent_phase = 2
                s.exchange(host.fileno())

            def expect(frame):
                self.assertEqual(self.mcu.recv(128), frame)

            def submit(cmd, value):
                token = client.request(cmd, value, time.monotonic())
                until(lambda: s.actions.busy and s.actions.goal is not None)
                return token

            heartbeat(0x2a)
            token = submit(ROTATE_MDEG, -5000)
            heartbeat(0x2a)
            expect(bytes.fromhex('aa 55 05 ce ff 04'))
            s.receive_velocity(Twist())  # normal 25 Hz match heartbeat
            heartbeat(0x2a)  # previous action's DONE is still latched
            heartbeat(0x18, 0x88)
            until(lambda: client.status(token) == 'STARTED')
            heartbeat(0x2a, 0x88)  # wheels still rolling
            self.assertTrue(s.actions.busy)
            self.assertFalse(s.actions.completion.done())
            heartbeat(0x2a)
            until(lambda: client.status(token) == 'DONE')
            for value in (-4660, 2490, 1000, -1000):
                token = submit(ROTATE_MDEG, value)
                heartbeat(0x0a)
                expect(encode_frame(5, struct.pack('<h', round(value / 100))))
                heartbeat(0x2a)  # stale DONE cannot complete even a small turn
                self.assertFalse(s.actions.completion.done())
                heartbeat(0x18, 0x88)
                until(lambda: client.status(token) == 'STARTED')
                heartbeat(0x2a, 0x88)
                self.assertFalse(s.actions.completion.done())
                heartbeat(0x2a)
                until(lambda: client.status(token) == 'DONE')
            token = submit(ROTATE_MDEG, 90000)
            heartbeat(0x0a)
            expect(bytes.fromhex('aa 55 05 84 03 9c'))
            heartbeat(0x18, 0x88)
            heartbeat(0x4a)
            expect(encode_frame(2))
            until(lambda: client.status(token) == 'FAILED')
            self.assertEqual(client.error, 'STM32_TURN_ERROR')
            for value in (0, 1):
                token = submit(GRIP, value)
                heartbeat(0x0a)
                expect(encode_frame(3, bytes([value])))
                s.actions.sent -= .11
                heartbeat(0x0a, 0x89 | (2 << (1 - value)))
                self.assertFalse(s.actions.completion.done())
                heartbeat(0x0a, 0x89 | (2 << value))
                until(lambda: client.status(token) == 'DONE')
            token = submit(ROTATE_MDEG, -70000)
            heartbeat(0x0a)
            expect(encode_frame(5, struct.pack('<h', -700)))
            heartbeat(0x18, 0x88)
            s.update_phase(UInt8(data=3))
            s.exchange(host.fileno())
            expect(encode_frame(4,b'\x03') + encode_frame(2))
            until(lambda: client.status(token) == 'FAILED')


    def test_restore_wrap_waits_for_stm32_and_checks_imu_before_nav(self):
        m = Match()
        self.addCleanup(m.destroy_node)
        m.state, m.changed, m.feedback = 'RESTORE', 1., 1
        m.reference, m.yaw = math.radians(-175), math.radians(175)
        m.send_goal = Mock()
        m.mcu = Mock()
        m.mcu.request.return_value = 4
        m.times['chassis'] = 1.2
        self.assertEqual(m.advance(1.2, .04), ZERO)
        m.mcu.request.assert_called_once_with(ROTATE_MDEG, 10000, 1.2)
        m.mcu.status.return_value = 'STARTED'
        m.yaw = m.reference
        m.times['chassis'] = 1.6
        m.advance(1.6, .04)
        m.send_goal.assert_not_called()
        m.mcu.status.return_value = 'DONE'
        m.times['chassis'] = 1.8
        m.advance(1.8, .04)
        m.send_goal.assert_not_called()
        m.times['chassis'] = 2.1
        m.advance(2.1, .04)
        self.assertEqual(m.state, 'CARRY')
        m.send_goal.assert_called_once()


    def test_autonomous_turn_keeps_bay_clearance_checks(self):
        m = Match()
        self.addCleanup(m.destroy_node)
        m.state = 'RESTORE'
        m.started = time.monotonic()
        m.pose = (.86, 0., 0.)
        m.mcu = Mock(active_request=(ROTATE_MDEG, 90000), error='')
        m.mcu.status.return_value = 'STARTED'
        m.blocker = lambda now: ''
        m.advance = lambda now, dt: ZERO
        m.tick()
        self.assertEqual((m.state, m.reason), ('END', 'Bay clearance reached'))


    def test_loss_of_imu(self):
        m = Match()
        self.addCleanup(m.destroy_node)
        now = time.monotonic()
        m.on_feedback(UInt16(data=0x89))
        m.state = 'CARRY'
        m.started = now
        m.tick()
        self.assertEqual((m.state, m.reason, m.output), ('END','missing imu',ZERO))


if __name__ == '__main__':
    unittest.main()
