"""Offline compatibility checks for the existing host-IMU turn utility."""
import math
from pathlib import Path
import sys
import unittest

NAV = Path(__file__).resolve().parents[1]
AX650 = NAV.parents[2]
sys.path.insert(0, str(AX650 / 'GC/ros2_ws/src/gc_rescue'))
sys.path.insert(0, str(NAV / 'scripts'))
from gc_link import Motion


class MotionCompatibilityTest(unittest.TestCase):
    def motion(self):
        motion = Motion()
        motion.now = 10.
        motion.pose = (0., 0., 0., 0.)
        return motion

    def test_custom_angle_tolerance_is_used_by_existing_vision_turn_utility(self):
        motion = self.motion()
        motion.angle_tolerance = math.radians(.85)
        motion.request('ROTATE_DEG', -90., 1)
        motion.pose = (0., 0., math.radians(-89.3), 0.)
        self.assertEqual(motion.step(True), (0., 0., 0.))
        self.assertEqual(motion.status, 'DONE')

    def test_custom_timeout_is_used_for_long_host_measured_turns(self):
        motion = self.motion()
        motion.timeout_s = 10.
        motion.request('ROTATE_DEG', -90., 1)
        motion.now = 17.
        self.assertNotEqual(motion.step(False), (0., 0., 0.))
        self.assertEqual(motion.status, 'ACTIVE')
        motion.now = 20.01
        self.assertEqual(motion.step(False), (0., 0., 0.))
        self.assertEqual(motion.status, 'FAILED_TIMEOUT')


if __name__ == '__main__':
    unittest.main()
