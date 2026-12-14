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
                     '-p', 'vision_config:=' + os.getenv('TEST_VISION_CONFIG', '/root/GC/config/vision.yaml'),
                     '-p', 'match:=true', '-p', 'arena_start_pose:=true',
                     '-r', 'mission/cmd_vel:=test/cmd', '-r', 'mission/grip:=test/grip',
                     '-r', 'mission/phase:=test/phase', '-r', 'initialpose:=test/pose'])


def tearDownModule():
    rclpy.shutdown()


class Integration(unittest.TestCase):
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

    def test_hsv_observations(self):
        import cv2
        import numpy as np
        from gc_robot_control.vision_node import MaterialVision
        from sensor_msgs.msg import Image
        m, v = Match(), MaterialVision()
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
        image = Image(width=width, height=height, encoding='rgb8', step=3*width,
                      data=cv2.cvtColor(hsv, cv2.COLOR_HSV2RGB).tobytes())
        v.observation_pub = Mock()
        v._image(image)
        m.on_frame(v.observation_pub.publish.call_args.args[0])
        self.assertEqual(m.frame.quality, 'OK')
        self.assertTrue(m.frame.roi_visible)
        self.assertEqual(len(m.frame.purple_regions), 1)
        self.assertIn('ordinary', [d.label for d in m.frame.detections])
        self.assertEqual(m.gc['grasp_roi_px'], v.config['grasp_roi_px'])
        self.assertEqual(m.gc['tracking'], v.config['tracking'])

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

    def test_readiness_with_hik_only(self):
        from geometry_msgs.msg import TransformStamped
        m = Match()
        self.addCleanup(m.destroy_node)
        now = time.monotonic()
        m.on_feedback(UInt16(data=0xa89))
        m.mcu.client.server_is_ready = Mock(return_value=True)
        m.times.update({k: now for k in ('imu', 'scan', 'odom', 'costmap', 'camera')})
        m.localized = True
        tf = TransformStamped()
        tf.header.stamp = m.get_clock().now().to_msg()
        tf.transform.translation.x = tf.transform.translation.y = -1.35
        tf.transform.rotation.z, tf.transform.rotation.w = 1., 0.
        m.tf.lookup_transform = Mock(return_value=tf)
        m.nav.server_is_ready = m.planner.server_is_ready = Mock(return_value=True)
        m.frame = Frame(1, now, width=640, height=480)
        m.gc.update(grasp_roi_px=[270, 250, 100, 100], pixel_to_deg=.1,
                    arming=dict(hik_camera_verified=True, material_colors_verified=True,
                                camera_geometry_verified=True, mechanism_verified=True,
                                delivery_result_verified=False))
        self.assertEqual(m.blocker(now), 'GC calibration required: delivery_result_verified')
        m.gc['arming']['delivery_result_verified'] = True
        self.assertEqual(m.blocker(now), '')
        m.gc['pixel_to_deg'] = None
        self.assertEqual(m.blocker(now), 'GC pixel_to_deg missing')
        m.gc['pixel_to_deg'] = .1
        m.gc['grasp_roi_px'][2] = 800
        self.assertEqual(m.blocker(now), 'GC calibration required: grasp_roi_px')

    def test_round_trip(self):
        m = Match()
        self.addCleanup(m.destroy_node)
        m.on_feedback(UInt16(data=0x289))
        m.phase = Mock()
        m.velocity = Mock()
        m.mcu = Mock(active_request=None, error='')
        m.mcu.status.return_value = 'DONE'
        m.mcu.request.return_value = 1
        m.context_pub = Mock()
        m.blocker = lambda now: ''
        m.send_goal = Mock(side_effect=lambda now: setattr(m, 'last_plan', now))
        m.gc.update(grasp_roi_px=[270, 250, 100, 100],
                    pixel_to_deg=.1, confirm_frames=2)
        m.yaw = 1.
        m.pose = (0., -.5, math.pi)
        m.odom = ZERO
        m.grid = NS(info=NS(resolution=.025, width=120, height=120,
                            origin=NS(position=NS(x=-1.5, y=-1.5))), data=[0]*14400)
        m.cells = []
        seen = set()
        start = time.monotonic()
        with patch('rescue_match.time.monotonic') as clock:
            clock.return_value = start
            m.tick()
            self.assertEqual(m.state, 'READY')
            m.on_start(UInt8(data=33))
            self.assertEqual(m.state, 'READY')
            m.on_start(UInt8(data=17))
            for i in range(1,260):
                now = start + i*.05
                clock.return_value = now
                state = m.state
                seen.add(state)
                if state == 'OBSERVE':
                    m.goal_done = True
                    m.yaw = 1. + math.radians(70)
                elif state == 'RESTORE' and m.action_token is not None:
                    self.assertEqual(m.mcu.request.call_args.args[:2], (ROTATE_MDEG, -70000))
                    m.yaw = m.reference
                elif state in ('PICKUP', 'FIRST_GREEN_CHECK'):
                    m.frame = Frame(i, now, width=640, height=480,
                                    purple_regions=[(260,260,140,140)] if state == 'FIRST_GREEN_CHECK' else [],
                                    detections=[Detection('ordinary',(300,280,40,40),.95)])
                elif state == 'CARRY':
                    m.path = [m.target[:2]]
                    m.goal_done = True
                    if m.output != ZERO:
                        self.assertLess(m.output[1], 0)
                        self.assertGreater(m.output[0], 0)
                        m.pose = m.target
                elif state == 'ENTRY':
                    self.assertEqual(m.slot,'A')
                    m.receive_entry(dict(slot='A',trip=1,inside=now-m.changed>.3,vx=.06,vy=0))
                elif state == 'REVERSE' and m.output[0] < 0:
                    m.odom = (-.23,0.,0.)
                m.tick()
                if m.trip > 1 or m.state == 'END':
                    break
            self.assertEqual(m.trip, 2, (m.state, m.reason, seen))
            self.assertEqual((m.state, m.controller.phase), ('PICKUP', 'SEARCH'))
            self.assertEqual(m.controller.task_id, 2)
            self.assertIn('RESTORE', seen)
            self.assertTrue({'OBSERVE','PICKUP','PICKUP_STOP','RESTORE','CARRY','ENTRY',
                             'DROP_STOP','LIFT','FIRST_GREEN_CHECK','REVERSE'}.issubset(seen))
            self.assertTrue(m.first_done)
            clock.return_value += 181.
            m.tick()
            self.assertEqual(m.state, 'END')
            self.assertEqual(m.output, ZERO)

    def test_drop_waits_for_lift_then_reverses(self):
        m = Match()
        self.addCleanup(m.destroy_node)
        m.cargo = 'B'
        m.odom = (.8, -.155, .05)
        m.yaw = m.reference = 0.
        m.state, m.changed, m.output = 'LIFT', 2., ZERO
        m.feedback = 1 | 4
        m.mcu = Mock()
        m.mcu.request.return_value = 1
        m.mcu.status.return_value = 'STARTED'
        self.assertEqual(m.advance(2.2, .04), ZERO)
        self.assertEqual(m.state, 'LIFT')
        self.assertEqual(m.mcu.request.call_args.args[:2], (GRIP, 0))
        self.assertEqual(m.advance(2.3, .04), ZERO)
        self.assertEqual(m.state, 'LIFT')
        m.mcu.status.return_value = 'DONE'
        m.feedback = 1 | 2
        self.assertEqual(m.advance(2.4, .04), ZERO)
        self.assertEqual((m.state, m.reverse_start), ('REVERSE', m.odom))
        self.assertLess(m.advance(2.5, .04)[0], 0)

    def test_restore_wrap_waits_for_stm32_and_checks_imu_before_nav(self):
        m = Match()
        self.addCleanup(m.destroy_node)
        m.state, m.changed, m.feedback = 'RESTORE', 1., 1
        m.reference, m.yaw = math.radians(-175), math.radians(175)
        m.send_goal = Mock()
        m.mcu = Mock()
        m.mcu.request.return_value = 4
        self.assertEqual(m.advance(1.2, .04), ZERO)
        m.mcu.request.assert_called_once_with(ROTATE_MDEG, 10000, 1.2)
        m.mcu.status.return_value = 'STARTED'
        m.yaw = m.reference
        m.advance(1.6, .04)
        m.send_goal.assert_not_called()
        m.mcu.status.return_value = 'DONE'
        m.advance(1.8, .04)
        m.send_goal.assert_not_called()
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

    def test_entry_needs_current_trip_and_slot(self):
        m = Match()
        self.addCleanup(m.destroy_node)
        m.yaw = m.reference = 0.
        m.state, m.changed, m.output = 'ENTRY', 3., ZERO
        m.trip, m.slot = 2, 'B'
        for trip, slot in [(1, 'B'), (2, 'A')]:
            m.receive_entry(dict(trip=trip, slot=slot, inside=True, vx=0., vy=0.))
        self.assertIsNone(m.entry)
        self.assertEqual(m.advance(3.3, .04), ZERO)
        self.assertEqual(m.state, 'ENTRY')
        self.assertEqual(m.advance(5.1, .04), ZERO)
        self.assertEqual(m.state, 'END')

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
