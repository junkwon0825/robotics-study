"""
MoveIt move_group에 관절 목표를 보내 '계획 + 실행'(Plan & Execute)을 요청하는 노드.

RViz MotionPlanning 패널의 [Plan & Execute] 버튼도 내부적으로 같은 액션
/move_action (moveit_msgs/action/MoveGroup)에 plan_only=False 요청을 보낸다.
RViz 버튼을 누를 수 없는 자동 검증·스크립트 상황에서 같은 경로를 시험하는 용도다.

  - planning group: SRDF에 정의된 관절 묶음. 이 로봇은 'arm'(joint1~4)과 'gripper'.

실행 예:
  ros2 run see2pick_control moveit_goal --ros-args -p group:=arm -p joints:="[0.5, -0.6, 0.3, 0.8]"
  ros2 run see2pick_control moveit_goal --ros-args -p group:=gripper -p joints:="[0.019]"
"""

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

# planning group별 목표로 지정할 관절 (SRDF 기준)
GROUP_JOINTS = {
    'arm': ['joint1', 'joint2', 'joint3', 'joint4'],
    'gripper': ['gripper_left_joint'],   # right는 mimic이라 left만 지정
}


class MoveItGoal(Node):
    """MoveGroup 액션 클라이언트."""

    def __init__(self):
        super().__init__('moveit_goal')
        self.declare_parameter('group', 'arm')
        self.declare_parameter('joints', [0.5, -0.6, 0.3, 0.8])
        # RViz 패널 기본값과 같게 맞춤 (Planning Time 5s, Attempts 10, Velocity/Accel 0.1)
        self.declare_parameter('planning_time', 5.0)
        self.declare_parameter('scaling', 0.1)
        self.client = ActionClient(self, MoveGroup, '/move_action')

    def send(self):
        """목표 관절값을 제약조건(Constraints)으로 만들어 move_group에 보낸다."""
        group = self.get_parameter('group').value
        values = list(self.get_parameter('joints').value)
        names = GROUP_JOINTS[group]

        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = group
        req.num_planning_attempts = 10
        req.allowed_planning_time = float(self.get_parameter('planning_time').value)
        req.max_velocity_scaling_factor = float(self.get_parameter('scaling').value)
        req.max_acceleration_scaling_factor = float(self.get_parameter('scaling').value)
        req.start_state.is_diff = True      # 시작 상태 = 현재 로봇 상태

        # 목표 = "각 관절이 이 값 ± 허용오차 안에 있을 것"
        c = Constraints()
        for n, v in zip(names, values):
            c.joint_constraints.append(JointConstraint(
                joint_name=n, position=float(v),
                tolerance_above=0.001, tolerance_below=0.001, weight=1.0))
        req.goal_constraints = [c]

        goal.planning_options.plan_only = False   # False = 계획 후 바로 실행 (Plan & Execute)

        if not self.client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('/move_action 서버 없음 (move_group 실행 중인지 확인)')
        gh_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, gh_future)
        gh = gh_future.result()
        if not gh.accepted:
            raise RuntimeError('목표 거부됨')
        res_future = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)
        res = res_future.result().result
        # MoveItErrorCodes: 1 = SUCCESS
        print(f'group={group} target={dict(zip(names, values))} '
              f'error_code={res.error_code.val} planning_time={res.planning_time:.3f}s '
              f'trajectory_points={len(res.planned_trajectory.joint_trajectory.points)}',
              flush=True)
        return res


def main(args=None):
    """한 번 보내고 종료."""
    rclpy.init(args=args)
    node = MoveItGoal()
    try:
        node.send()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
