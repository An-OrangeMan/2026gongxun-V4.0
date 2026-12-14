"""Hardware-free checks for the current GC pickup/G movement boundary."""
import math
from pathlib import Path
import sys
import unittest

NAV = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(NAV.parents[2] / 'GC/ros2_ws/src/gc_rescue'))
sys.path.insert(0, str(NAV / 'scripts'))

from gc_link import Motion, Pickup
from gc_rescue.chassis import STOP, VISION
from gc_rescue.core import Detection, Frame
from field_motion import ZERO


def config():
    return {
        'confirm_frames': 1, 'frame_timeout_s': .5, 'confidence': .65,
        'pixel_to_deg': .08, 'turn_sign': -1,
        'fine_center_px': 8, 'coarse_center_px': 30,
        'fine_turn_min_deg': 6., 'fine_turn_max_deg': 10.,
        'fine_turn_max_tries': 7, 'search_direction': 'right',
        'search_angular_rps': .35, 'approach_mps': .04,
        'obstacle_back_m': .08, 'obstacle_turn_deg': 20.,
        'grasp_roi_px': [500, 800, 400, 250],
    }


def frame(number=1, at=10., items=()):
    return Frame(number, at, list(items), width=1440, height=1080)


def pickup(trip=1, first_done=False):
    return Pickup(config(), 1, 1, trip, first_done, lambda event: None)


class HikPickupTest(unittest.TestCase):
    def test_retried_first_trip_still_selects_only_green(self):
        p = pickup(trip=4, first_done=False)
        f = frame(items=[Detection('ordinary', (700, 400, 40, 40), .9),
                         Detection('injured', (700, 850, 40, 40), .9)])
        p.step(f, 10., (0., 0., 0.), 0., 1)
        self.assertEqual(p.controller.reserved_mode, 'A')
        self.assertFalse(p.controller.first_done)

    def test_verified_first_delivery_enables_orange_priority(self):
        p = pickup(trip=2, first_done=True)
        p.step(frame(items=[Detection('injured', (700, 850, 40, 40), .9)]),
               10., (0., 0., 0.), 0., 1)
        self.assertEqual(p.controller.reserved_mode, 'C')

    def test_close_feedback_between_frames_and_handover_needs_stop(self):
        p = pickup()
        c = p.controller
        c.task = {'id': 1, 'mode': 'A', 'target_class': 'ordinary'}
        c._transition('02', 'CLOSE', 10.)
        f = frame()
        p.step(f, 10., (0., 0., 0.), 0., 1)
        self.assertEqual(p.grip, 1)
        # Same camera frame, closed-endpoint feedback received while moving.
        self.assertEqual(p.step(f, 10.11, (0., 0., 0.), 0., 4), ZERO)
        self.assertEqual(c.phase, 'TO_NAV_STOP')
        self.assertIsNone(p.cargo)
        p.step(f, 10.12, (0., 0., 0.), 0., 4)
        self.assertIsNone(p.cargo)
        p.step(f, 10.13, (0., 0., 0.), 0., 5)
        self.assertEqual(p.cargo, 'A')
        self.assertEqual(p.cargo_task['id'], 1)
        self.assertFalse(c.first_done)

    def test_expired_image_clears_motion_and_velocity(self):
        p = pickup()
        f = frame()
        p.step(f, 10., (0., 0., 0.), 0., 1)
        self.assertNotEqual(p.cmd, ZERO)
        p.motion.active = True
        self.assertEqual(p.step(f, 10.6, (0., 0., 0.), 0., 1), ZERO)
        self.assertFalse(p.motion.active)
        self.assertEqual(p.controller.phase, 'SAFE_HOLD')

    def test_rotation_continues_in_stop_mode_and_restores_vision(self):
        p = pickup()
        c = p.controller
        c._transition('01', 'ALIGN', 10.)
        c.motion_signature = ('ROTATE_DEG', 5.)
        p.mode = STOP
        f = frame()
        cmd = p.step(f, 10., (0., 0., 0.), 0., 1)
        self.assertGreater(cmd[2], 0.)
        self.assertFalse(p.error)
        # Only measured IMU heading plus stopped feedback can complete this.
        self.assertEqual(p.step(f, 10.1, (0., 0., 0.), math.radians(5.), 1), ZERO)
        self.assertEqual(p.motion.status, 'DONE')
        p.step(f, 10.2, (0., 0., 0.), math.radians(5.), 1)
        self.assertEqual(c.mode_request, VISION)
        p.step(f, 10.3, (0., 0., 0.), math.radians(5.), 1)
        self.assertEqual(p.mode, VISION)
        self.assertEqual(c.phase, 'ALIGN_RECHECK')
        self.assertIsNone(c.motion_signature)
        self.assertFalse(p.error)

    def test_repeated_frame_does_not_increase_confirmation(self):
        cfg = config()
        cfg['confirm_frames'] = 3
        p = Pickup(cfg, 1, 1, 1, False, lambda event: None)
        f = frame(items=[Detection('ordinary', (700, 400, 40, 40), .9)])
        for now in (10., 10.02, 10.04):
            p.step(f, now, (0., 0., 0.), 0., 1)
        self.assertEqual(f.detections[0].hits, 1)
        self.assertEqual(p.controller.phase, 'SEARCH')

    def test_repeated_frame_at_handover_is_tracked_once(self):
        p = pickup()
        p.controller.task = {'id': 1, 'mode': 'A', 'target_class': 'ordinary'}
        p.controller._transition('03', 'TO_NAV_STOP', 10.)
        f = frame(items=[Detection('ordinary', (700, 400, 40, 40), .9)])
        for now in (10., 10.02, 10.04):
            p.step(f, now, (0., 0., 0.), 0., 0)
        self.assertEqual(f.detections[0].hits, 1)
        self.assertIsNone(p.cargo)

    def test_single_roi_pickup_reaches_handover_without_verifier(self):
        p = pickup()
        for number, at, feedback in (
                (1, 10., 1), (2, 10.04, 1), (3, 10.08, 1),
                (4, 10.20, 3), (5, 10.24, 3), (6, 10.28, 3),
                (7, 10.32, 3), (8, 10.36, 3), (9, 10.48, 5),
                (10, 10.52, 5)):
            f = frame(number, at, [Detection('ordinary', (700, 880, 40, 40), .9)])
            p.step(f, at, (0., 0., 0.), 0., feedback)
            self.assertFalse(p.error)
        self.assertEqual(p.cargo, 'A')
        self.assertEqual(p.controller.phase, 'TO_NAV_STOP')


if __name__ == '__main__':
    unittest.main()
