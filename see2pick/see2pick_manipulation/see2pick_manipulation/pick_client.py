"""
pick: PickCube 액션 클라이언트 CLI.

  ros2 run see2pick_manipulation pick --color red
  ros2 run see2pick_manipulation pick --color blue --timeout 120

feedback(phase)를 받을 때마다 출력하고, 끝나면 결과(success, failure_reason, duration_s,
motion_path)를 출력한다. 성공이면 종료 코드 0, 실패면 1.
"""

import argparse
import json
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from see2pick_interfaces.action import PickCube


def main(argv=None):
    ap = argparse.ArgumentParser(prog='pick')
    ap.add_argument('--color', required=True, help='red | green | blue')
    ap.add_argument('--timeout', type=float, default=120.0, help='결과를 기다릴 시간 [s]')
    ap.add_argument('--detail', action='store_true', help='detail_json도 출력')
    a = ap.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])
    rclpy.init()
    node = Node('pick_client')
    client = ActionClient(node, PickCube, 'pick_cube')
    rc = 1
    try:
        if not client.wait_for_server(timeout_sec=10.0):
            print('pick_cube 액션 서버 없음 (demo.launch.py가 떠 있는지 확인)')
            return 1
        fut = client.send_goal_async(
            PickCube.Goal(color=a.color),
            feedback_callback=lambda fb: print(f'phase: {fb.feedback.phase}', flush=True))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            print('goal 거부됨 (모르는 색이거나 다른 goal 실행 중)')
            return 1
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(node, rf, timeout_sec=a.timeout)
        if rf.result() is None:
            print(f'{a.timeout} s 안에 결과 없음')
            return 1
        r = rf.result().result
        print(f'success={r.success} failure_reason={r.failure_reason!r} '
              f'duration_s={r.duration_s:.2f} motion_path={r.motion_path}')
        if a.detail:
            print(json.dumps(json.loads(r.detail_json), indent=1, ensure_ascii=False))
        rc = 0 if r.success else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
