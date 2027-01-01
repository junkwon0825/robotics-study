"""
MoveIt 없이 ros2_control 컨트롤러에 직접 명령을 보내는 노드.

흐름:
  1) 팔:     /arm_controller/follow_joint_trajectory   (control_msgs/action/FollowJointTrajectory)
             관절 목표 1개를 보내고 도착할 때까지 기다린다.
  2) 그리퍼: /gripper_controller/gripper_cmd           (control_msgs/action/GripperCommand)
             열기 -> 닫기 순서로 보낸다.
  3) /joint_states에서 최종 관절값을 읽어 목표와의 차이를 표로 출력한다.

액션(action)이란?
  서비스처럼 "요청 -> 결과"지만, 시간이 오래 걸리는 일(팔 이동 등)을 위해
  중간 진행 상황(feedback)을 받을 수 있고, 도중에 취소할 수도 있는 통신 방식이다.

실행 예:
  ros2 run see2pick_control move_joints
  ros2 run see2pick_control move_joints --ros-args -p joint_goal:="[0.3, -0.5, 0.4, 0.5]"
"""

import math
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

# 팔 컨트롤러가 제어하는 관절 이름 (open_manipulator_bringup의
# hardware_controller_manager.yaml의 arm_controller.joints와 같아야 한다)
ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
# 그리퍼 컨트롤러가 제어하는 관절 (gripper_right_joint는 URDF에서 left를 따라 움직이는 mimic 관절)
GRIPPER_JOINT = 'gripper_left_joint'


class MoveJoints(Node):
    """팔 관절 목표 1개 + 그리퍼 열기/닫기를 액션으로 보내는 노드."""

    def __init__(self):
        super().__init__('move_joints')

        # --- 파라미터: 실행할 때 --ros-args -p 이름:=값 으로 바꿀 수 있다 ---
        # 관절 목표 [rad]. URDF 한계: j1 ±3.14, j2 [-1.5, 1.5], j3 [-1.5, 1.4], j4 [-1.7, 1.97]
        self.declare_parameter('joint_goal', [0.4, -0.3, 0.2, 0.6])
        self.declare_parameter('move_time', 3.0)          # 목표까지 걸릴 시간 [s]
        self.declare_parameter('gripper_open', 0.019)     # 그리퍼 열기 위치 [m] (SRDF 'open')
        self.declare_parameter('gripper_close', -0.01)    # 그리퍼 닫기 위치 [m] (SRDF 'close')
        self.declare_parameter('gripper_max_effort', 1.0)  # 최대 힘 [N]

        # --- 액션 클라이언트: (액션 타입, 액션 이름) ---
        self.arm_client = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.gripper_client = ActionClient(
            self, GripperCommand, '/gripper_controller/gripper_cmd')

        # --- /joint_states 구독: 가장 최근 관절값을 저장해 둔다 ---
        self.latest_joints = {}
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)

    def on_joint_states(self, msg):
        """joint_state_broadcaster가 보내는 현재 관절값을 이름->값 사전에 저장."""
        self.latest_joints = dict(zip(msg.name, msg.position))

    # ------------------------------------------------------------------
    def run_action(self, client, goal, label):
        """
        액션 목표를 보내고 결과가 올 때까지 기다린다.

        액션은 두 단계로 진행된다:
          1) send_goal_async  -> 서버가 목표를 '수락'했는지 응답
          2) get_result_async -> 일이 끝난 뒤 '결과' 응답
        """
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(f'{label}: 액션 서버를 찾을 수 없음')
        goal_handle = self._wait(client.send_goal_async(goal))
        if not goal_handle.accepted:
            raise RuntimeError(f'{label}: 목표가 거부됨')
        self.get_logger().info(f'{label}: 목표 수락됨, 실행 중...')
        result = self._wait(goal_handle.get_result_async())
        return result.result

    def _wait(self, future):
        """future가 끝날 때까지 노드를 spin (그동안 /joint_states 콜백도 처리됨)."""
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def spin_for(self, seconds):
        """지정 시간 동안 콜백을 처리하며 대기 (정착 시간 + 최신 joint_states 수신)."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    # ------------------------------------------------------------------
    def move_arm(self, positions, move_time):
        """FollowJointTrajectory: 궤적(trajectory) = 시간에 따른 관절 위치 점들의 목록."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM_JOINTS
        point = JointTrajectoryPoint()
        point.positions = list(positions)
        sec = int(move_time)
        point.time_from_start = Duration(sec=sec, nanosec=int((move_time - sec) * 1e9))
        goal.trajectory.points = [point]   # 점 1개: "move_time초 뒤에 이 자세"
        result = self.run_action(self.arm_client, goal, 'arm')
        # error_code 0 = SUCCESSFUL
        self.get_logger().info(f'arm 결과: error_code={result.error_code} {result.error_string}')
        return result

    def move_gripper(self, position, max_effort, label):
        """GripperCommand: 목표 위치[m]와 최대 힘[N]을 보낸다."""
        goal = GripperCommand.Goal()
        goal.command.position = position
        goal.command.max_effort = max_effort
        result = self.run_action(self.gripper_client, goal, label)
        self.get_logger().info(
            f'{label} 결과: position={result.position:.4f} reached_goal={result.reached_goal} '
            f'stalled={result.stalled}')
        return result

    def report(self, targets):
        """목표와 /joint_states 최종값의 차이를 관절별로 출력."""
        lines = ['joint | target | final(/joint_states) | error(final-target)']
        for name, target in targets.items():
            final = self.latest_joints.get(name, math.nan)
            lines.append(f'{name} | {target:+.4f} | {final:+.6f} | {final - target:+.3e}')
        print('\n'.join(lines), flush=True)


def main(args=None):
    """팔 이동 -> 그리퍼 열기 -> 닫기 -> 결과표 출력."""
    rclpy.init(args=args)
    node = MoveJoints()
    try:
        goal = list(node.get_parameter('joint_goal').value)
        move_time = float(node.get_parameter('move_time').value)
        g_open = float(node.get_parameter('gripper_open').value)
        g_close = float(node.get_parameter('gripper_close').value)
        effort = float(node.get_parameter('gripper_max_effort').value)

        node.move_arm(goal, move_time)
        node.spin_for(1.0)                 # 도착 후 1초 정착 + 최신 관절값 수신
        print('== arm: 목표 vs 최종 ==')
        node.report(dict(zip(ARM_JOINTS, goal)))

        node.move_gripper(g_open, effort, 'gripper open')
        node.spin_for(1.0)
        print('== gripper open ==')
        node.report({GRIPPER_JOINT: g_open})

        node.move_gripper(g_close, effort, 'gripper close')
        node.spin_for(1.0)
        print('== gripper close ==')
        node.report({GRIPPER_JOINT: g_close})
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
