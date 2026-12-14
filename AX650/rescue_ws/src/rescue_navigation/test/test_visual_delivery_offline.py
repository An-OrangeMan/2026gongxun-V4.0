"""Run the real G delivery methods and assertions without ROS, UART or motors.

The ROS integration tests remain in test_match_ros.py for device validation.
Here their direct state/geometry assertions run against real Match methods;
only Node construction, publishers and navigation clients use memory ports.
"""
import ast
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

import yaml

NAV = Path(__file__).resolve().parents[1]
GC = NAV.parents[2] / 'GC'
sys.path.insert(0, str(GC / 'ros2_ws/src/gc_rescue'))
sys.path.insert(0, str(NAV / 'scripts'))
from gc_rescue.core import Detection, Frame, Tracker, contains
from gc_rescue.docking import DockingController
from gc_rescue.perception import PERCEPTION_SWITCH_TIMEOUT_S, perception_mode_for_phase
from gc_rescue.protocol import ROTATE_MDEG
from field_motion import ZERO, clip, enters_bay, destination, follow, heading, limit_xy
from field_motion import observation, obstacle_cells, obstructed, wrap
from gc_link import Pickup


class MemoryNode:
    def __init__(self, _name):
        self.parameters = yaml.safe_load((NAV / 'config/match.yaml').read_text(encoding='utf-8'))[
            'rescue_match']['ros__parameters']
        self.parameters.update(gc_config=str(GC / 'config/mission.yaml'),
                               vision_config=str(GC / 'config/vision.yaml'))

    def declare_parameter(self, key, default):
        return NS(value=self.parameters.get(key, default))

    def create_publisher(self, *args): return Mock()
    def create_subscription(self, *args): return Mock()
    def create_timer(self, *args): return Mock()
    def get_logger(self): return Mock()
    def destroy_node(self): pass


class Twist:
    def __init__(self):
        self.linear, self.angular = NS(x=0., y=0., z=0.), NS(x=0., y=0., z=0.)


source_path = NAV / 'scripts/rescue_match.py'
source = ast.parse(source_path.read_text(encoding='utf-8'))
kept = [item for item in source.body
        if isinstance(item, ast.ClassDef) or isinstance(item, ast.FunctionDef) and item.name != 'main']
namespace = dict(Node=MemoryNode, json=json, math=math, Path=Path, time=time, yaml=yaml,
                 Frame=Frame, Detection=Detection, Tracker=Tracker, contains=contains,
                 DockingController=DockingController,
                 perception_mode_for_phase=perception_mode_for_phase,
                 PERCEPTION_SWITCH_TIMEOUT_S=PERCEPTION_SWITCH_TIMEOUT_S,
                 ROTATE_MDEG=ROTATE_MDEG, Pickup=Pickup, ZERO=ZERO,
                 clip=clip, enters_bay=enters_bay, destination=destination, follow=follow,
                 heading=heading, limit_xy=limit_xy, observation=observation,
                 obstacle_cells=obstacle_cells, obstructed=obstructed, wrap=wrap,
                 Buffer=Mock, TransformListener=Mock, ActionClient=Mock, McuActionPort=Mock,
                 ComputePathToPose=Mock(), NavigateToPose=Mock(), Twist=Twist,
                 qos_profile_sensor_data=object())
for name in ('PoseStamped', 'PoseWithCovarianceStamped', 'Vector3Stamped', 'OccupancyGrid',
             'Odometry', 'LaserScan', 'Bool', 'String', 'UInt8', 'UInt16'):
    namespace[name] = lambda **kwargs: NS(**kwargs)
exec(compile(ast.Module(body=kept, type_ignores=[]), str(source_path), 'exec'), namespace)

tests_path = NAV / 'test/test_match_ros.py'
tests = ast.parse(tests_path.read_text(encoding='utf-8'))
integration = next(item for item in tests.body if isinstance(item, ast.ClassDef)
                   and item.name == 'Integration')
selected = {
    'delivery_fixture', 'open_and_confirm',
    'test_arrival_is_task_bound_once_and_does_not_finish_placement',
    'test_docking_stale_feedback_holds_and_cannot_open',
    'test_visual_docking_rear_stop_and_open_finish_without_external_result',
    'test_real_roi2_roi3_docking_and_post_stop_feedback',
    'test_release_requires_fresh_stopped_feedback_after_open_request',
    'test_first_green_needs_release_then_new_confirmed_frames',
    'test_green_outside_purple_keeps_A',
    'test_forward_travel_limit_starts_after_sideways_alignment',
}
integration.name = 'VisualDeliveryOfflineTest'
integration.body = [item for item in integration.body if isinstance(item, ast.FunctionDef)
                    and item.name in selected]
namespace.update(unittest=unittest, Mock=Mock, NS=NS)
exec(compile(ast.Module(body=[integration], type_ignores=[]), str(tests_path), 'exec'), namespace)
VisualDeliveryOfflineTest = namespace['VisualDeliveryOfflineTest']


if __name__ == '__main__':
    unittest.main()
