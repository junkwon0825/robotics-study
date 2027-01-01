"""
launch_testing 스모크 테스트: pick_controller만 띄워(시뮬레이션 없이) 액션 서버가 뜨고 goal을 받는지 본다.

시뮬레이션이 없으므로 /cube_estimates가 오지 않는다 → goal은 수락되고 not_detected로 끝나야 한다.
모르는 색은 거부되어야 한다.
"""

import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.action import ActionClient
from see2pick_interfaces.action import PickCube


@pytest.mark.launch_test
def generate_test_description():
    ctrl = launch_ros.actions.Node(
        package='see2pick_manipulation', executable='pick_controller', output='screen',
        parameters=[{'detect_timeout_s': 1.0, 'use_moveit': False}])
    return launch.LaunchDescription([ctrl, launch_testing.actions.ReadyToTest()]), {'ctrl': ctrl}


class TestPickActionServer(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_pick_client')
        cls.client = ActionClient(cls.node, PickCube, 'pick_cube')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _wait(self, fut, timeout):
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return fut.result()

    def test_server_accepts_goal_and_reports_not_detected(self):
        self.assertTrue(self.client.wait_for_server(timeout_sec=20.0), 'pick_cube 서버 없음')
        phases = []
        fut = self.client.send_goal_async(
            PickCube.Goal(color='red'),
            feedback_callback=lambda fb: phases.append(fb.feedback.phase))
        gh = self._wait(fut, 10.0)
        self.assertIsNotNone(gh)
        self.assertTrue(gh.accepted)
        res = self._wait(gh.get_result_async(), 15.0)
        self.assertIsNotNone(res)
        self.assertFalse(res.result.success)
        self.assertEqual(res.result.failure_reason, 'not_detected')
        self.assertIn('detect', phases)

    def test_unknown_color_rejected(self):
        self.assertTrue(self.client.wait_for_server(timeout_sec=20.0))
        gh = self._wait(self.client.send_goal_async(PickCube.Goal(color='yellow')), 10.0)
        self.assertIsNotNone(gh)
        self.assertFalse(gh.accepted)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
