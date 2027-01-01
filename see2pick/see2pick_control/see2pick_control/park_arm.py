"""
park_arm: 팔을 큐브 배치 영역 위에서 치운 자세로 보낸다(카메라 이미지에는 팔 일부가 보인다)(그리퍼는 건드리지 않음).

기본 자세 [3.0, -1.0, 0.7, 0.3]: SRDF 'home'(0, -1, 0.7, 0.3)에서 joint1만 3.0 rad 돌린 자세.
'home'을 그대로 쓰면 그리퍼가 x≈0.16 m, z≈0.20 m(작업 영역 바로 위)에 와서 위에서 내려다보는
카메라를 가린다(정기구학 손계산, 4-A단계). joint1을 뒤로 돌리면 그리퍼가 x≈-0.16 m로 간다.

실행: ros2 run see2pick_control park_arm [--ros-args -p joint_goal:="[...]"]
"""

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']


class ParkArm(Node):

    def __init__(self):
        super().__init__('park_arm')
        self.declare_parameter('joint_goal', [3.0, -1.0, 0.7, 0.3])
        self.declare_parameter('move_time', 4.0)
        self.client = ActionClient(self, FollowJointTrajectory,
                                   '/arm_controller/follow_joint_trajectory')

    def run(self):
        goal_pos = list(self.get_parameter('joint_goal').value)
        t = float(self.get_parameter('move_time').value)
        if not self.client.wait_for_server(timeout_sec=30.0):
            self.get_logger().error('arm_controller 액션 서버 없음')
            return 1
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = goal_pos
        pt.time_from_start = Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))
        goal.trajectory.points = [pt]
        fut = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=30.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().error('목표 거부됨 또는 30 s 안에 응답 없음')
            return 1
        res_fut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut, timeout_sec=30.0)
        if res_fut.result() is None:
            self.get_logger().error('30 s 안에 결과 없음')
            return 1
        res = res_fut.result().result
        self.get_logger().info(f'park 결과: error_code={res.error_code} goal={goal_pos}')
        return 0 if res.error_code == 0 else 1


def main(args=None):
    rclpy.init(args=args)
    node = ParkArm()
    rc = 1
    try:
        rc = node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == '__main__':
    main()
