"""No ROS graph, serial devices, motors or camera required. Uses the actual GC library."""
from math import hypot, pi, radians
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from field_motion import (ZERO, bay_clearance, destination, enters_bay, fill_bays,
                          follow, heading, observation, obstacle_cells, obstructed, wrap)
from gc_link import Pickup, read_entry
from gc_rescue.core import Detection, Frame
from gc_rescue.protocol import GRIP, ROTATE_MDEG

CFG = yaml.safe_load((ROOT / 'config/match.yaml').read_text())['rescue_match']['ros__parameters']


class MotionTests(unittest.TestCase):
    def test_all_routes(self):
        for team, letters in [(1, 'AAB'), (2, 'DDC')]:
            for mode, expected in zip('ABC', letters):
                slot, (x, y, theta) = destination(team, mode, CFG)
                self.assertEqual(slot, expected)
                self.assertEqual(theta, pi if team == 1 else 0)
                self.assertEqual(x < 0, team == 1)
                self.assertEqual(y < 0, expected in 'AC')
        for zone in range(1, 5):
            x, y, t = observation(zone, .65)
            self.assertLess(y*t, 0)
            self.assertEqual(y < 0, zone in (1, 3))

    def test_wrap_and_sign(self):
        self.assertAlmostEqual(heading(radians(179), radians(-179), CFG), radians(-4))
        self.assertLess(heading(0, .2, CFG), 0)
        self.assertGreater(heading(0, -.2, CFG), 0)
        self.assertAlmostEqual(wrap(2*pi), 0)

    def test_holonomic_track(self):
        for team in (1, 2):
            for mode in 'ABC':
                slot, target = destination(team, mode, CFG)
                pose = [0., 0., target[2]]
                cmd = ZERO
                for _ in range(160):
                    cmd = follow([target[:2]], pose, target, 0.04, cmd, .04, CFG)
                    self.assertLessEqual(hypot(*cmd[:2]), .5000001)
                    if cmd[0]:
                        self.assertNotEqual(cmd[1], 0)
                        self.assertAlmostEqual(cmd[2], 0.08)
                    for j in range(2):
                        pose[j] += cmd[j]*.04*(-1 if team == 1 else 1)
                self.assertLessEqual(hypot(pose[0]-target[0], pose[1]-target[1]), .04)
        cmd = follow([(1., 1.)], ZERO, (1., 1., 0), -.5, ZERO, .04, CFG)
        self.assertEqual(cmd, (0., 0., -.5))

    def test_loaded_sweep(self):
        grid = NS(info=NS(resolution=.025, width=120, height=120,
                          origin=NS(position=NS(x=-1.5, y=-1.5))), data=[0]*14400)
        args = ZERO, (.35, 0., 0.), CFG['loaded_bounds'], .45
        self.assertFalse(obstructed(grid, obstacle_cells(grid), *args))
        grid.data[60*120 + 74] = 100
        self.assertTrue(obstructed(grid, obstacle_cells(grid), *args))
        self.assertFalse(obstructed(grid, obstacle_cells(grid), ZERO, (-.1, 0., 0.), CFG['loaded_bounds'], .45))

    def test_slot_bound_confirmation(self):
        feedback = dict(slot='A', trip=1, inside=True, vx=0, vy=0)
        self.assertIsNone(read_entry(feedback, 2, 'A'))
        self.assertIsNone(read_entry(feedback, 1, 'B'))
        self.assertEqual(read_entry(feedback, 1, 'A'), (True, 0, 0))
        with self.assertRaises(ValueError):
            read_entry({**feedback, 'inside': 'no'}, 1, 'A')


class ArenaTests(unittest.TestCase):
    body = (.154, .130, .128)

    def test_two_maps_both_bays_and_all_four_staging_points(self):
        for size, resolution, origin in ((137, .025, -1.7125), (340, .01, -1.70)):
            grid = NS(info=NS(width=size, height=size, resolution=resolution,
                              origin=NS(position=NS(x=origin, y=origin))),
                      data=[0]*(size*size))

            def at(x, y):
                return int((y-origin)/resolution)*size + int((x-origin)/resolution)

            grid.data[at(0, .4)] = 100
            grid.data[at(-1.6, -.4)] = -1
            fill_bays(grid)
            self.assertEqual(grid.data[at(0, .4)], 100)
            self.assertEqual(grid.data[at(-1.6, -.4)], -1)
            for sign in (-1, 1):
                for y in (-.32, -.155, 0., .155, .32):
                    self.assertEqual(grid.data[at(sign*1.14, y)], 100)
                    self.assertEqual(grid.data[at(sign*1.36, y)], 100)
                self.assertEqual(grid.data[at(sign*1.3, .39)], 0)
                self.assertEqual(grid.data[at(sign*1.10, 0.)], 0)
            for key in 'ABCD':
                self.assertEqual(grid.data[at(*CFG['point_'+key])], 0)

    def test_guard_both_sides_and_stopping_distance(self):
        for sign, yaw in [(-1, pi), (1, 0)]:
            for y in (-.155, .155):
                pose = (sign*.93, y, yaw)
                self.assertAlmostEqual(bay_clearance(pose, self.body), .056)
                self.assertTrue(enters_bay(pose, (.2, 0, 0), self.body, .45, .02))
                self.assertFalse(enters_bay(pose, (-.08, 0, 0), self.body, .45, .02))
                self.assertFalse(enters_bay(pose, (.03, 0, 0), self.body, .45, .02))
                self.assertTrue(enters_bay(pose, (.03, 0, 0), CFG['loaded_bounds'], .45, .02))
                self.assertTrue(enters_bay((sign*.97, y, yaw), (.02, 0, 0),
                                           self.body, .45, .02))
                self.assertFalse(enters_bay((sign*.97, y, yaw), (-.03, 0, 0),
                                            self.body, .45, .02))

    def test_side_approach_rotation_and_clear_corner(self):
        self.assertTrue(enters_bay((1.12, .50, 0), (0, -.1, 0), self.body, .45, .02))
        self.assertTrue(enters_bay((.96, 0, 0), (0, 0, .4), self.body, .45, .02))
        self.assertFalse(enters_bay((1.35, 1.35, pi), (.50, 0, 0), self.body, .45, .02))


class GcTests(unittest.TestCase):
    def setUp(self):
        self.actions = Mock(error='')
        self.actions.request.return_value = 1
        self.actions.status.return_value = 'DONE'
        self.pick = Pickup(dict(confirm_frames=2, confidence=.65, grasp_roi_px=[280, 280, 90, 100],
                                approach_mps=.04, search_direction='right', search_angular_rps=.35,
                                fine_center_px=5, pixel_to_deg=.1, turn_sign=-1, fine_turn_min_deg=.5,
                                fine_turn_max_deg=5, fine_turn_max_tries=3, frame_timeout_s=.5),
                           1, 1, 1, False, lambda e: None, self.actions)
        self.i = 0

    def step(self, x=320, yaw=0.0, label='ordinary'):
        self.i += 1
        now = 100+self.i*.1
        f = Frame(self.i, now, width=640, height=480,
                  detections=[Detection(label, (x-20, 280, 40, 40), .95)])
        return self.pick.step(f, now, ZERO, yaw, 1)

    def test_real_gc_once_per_frame(self):
        phases = set()
        for _ in range(32):
            self.step()
            phases.add(self.pick.controller.phase)
            if self.pick.cargo:
                break
        self.assertIn('ALIGN', phases)
        self.assertTrue({'OPEN_FOR_APPROACH', 'GRIP_RECHECK', 'CLOSE'} <= phases)
        self.assertEqual(self.pick.cargo, 'A')
        self.assertEqual([c.args[:2] for c in self.actions.request.call_args_list],
                         [(GRIP, 0), (GRIP, 1)])

    def test_vision_turn_port(self):
        self.actions.status.return_value = 'STARTED'
        out = [self.step(340) for _ in range(8)]
        self.assertLess(out[0][2], 0)  # rightward scan
        self.assertEqual(self.actions.request.call_args.args[:2], (ROTATE_MDEG, -2000))
        self.assertEqual(out[-1], ZERO)
        self.assertEqual(self.pick.controller.phase, 'ALIGN')
        self.actions.status.return_value = 'DONE'
        for _ in range(6):
            self.step(320, radians(-2))
        self.assertEqual(self.pick.controller.align_tries, 1)
        self.actions.request.assert_called_once()

    def test_visual_alignment_receives_turn_error(self):
        self.actions.error = 'STM32_TURN_ERROR'
        self.actions.status.return_value = 'FAILED'
        for _ in range(8):
            self.step(340)
            if self.pick.error:
                break
        self.assertEqual(self.pick.error, 'STM32_TURN_ERROR')
        self.assertIsNone(self.pick.cargo)

    def test_danger_does_not_begin_delivery(self):
        for _ in range(30):
            self.step(label='danger')
        self.actions.request.assert_not_called()
        self.assertIsNone(self.pick.cargo)

    def test_first_green_requires_distinct_post_lift_frames(self):
        self.pick.begin_green_check(100.)

        def sample(i, at):
            return Frame(i, at, width=640, height=480, purple_regions=[(260, 260, 150, 150)],
                         detections=[Detection('ordinary', (300, 280, 40, 40), .95)])

        self.assertIsNone(self.pick.check_green(sample(1, 99.9), 100.1))
        self.assertIsNone(self.pick.check_green(sample(2, 100.2), 100.2))
        f = sample(3, 100.3)
        self.assertIsNone(self.pick.check_green(f, 100.3))
        self.assertIsNone(self.pick.check_green(f, 100.4))
        self.assertIs(self.pick.check_green(sample(4, 100.5), 100.5), True)

    def test_first_green_outside_purple_retries_a(self):
        self.pick.begin_green_check(100.)
        for i in range(1, 17):
            f = Frame(i, 100.+i*.1, width=640, height=480, purple_regions=[(0, 0, 100, 100)],
                      detections=[Detection('ordinary', (300, 280, 40, 40), .95)])
            result = self.pick.check_green(f, f.at)
            if result is not None:
                break
        self.assertIs(result, False)
        self.pick = Pickup(self.pick.controller.cfg, 1, 1, 2, result, lambda e: None, self.actions)
        for _ in range(8):
            self.step(label='injured')
        self.assertEqual(self.pick.controller.reserved_mode, 'A')
        self.assertIsNone(self.pick.cargo)


if __name__ == '__main__':
    unittest.main()
