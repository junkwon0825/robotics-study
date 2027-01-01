"""
서비스(Service) 서버 예제 노드.

- 토픽이 "일방적으로 계속 보내는 방송"이라면, 서비스는 "요청 1번 -> 응답 1번"인 함수 호출이다.
- 서비스 타입은 요청(request)과 응답(response) 두 부분으로 이루어진다.
  여기서 쓰는 example_interfaces/srv/AddTwoInts:
      요청:  int64 a, int64 b
      응답:  int64 sum

실행:  ros2 run see2pick_basics service
호출:  ros2 service call /see2pick/add_two_ints example_interfaces/srv/AddTwoInts "{a: 2, b: 3}"
"""

from example_interfaces.srv import AddTwoInts   # 서비스 타입은 .srv 모듈에서 가져온다
import rclpy
from rclpy.node import Node


class AddTwoIntsServer(Node):
    """두 정수를 받아 합을 돌려주는 서비스 서버."""

    def __init__(self):
        super().__init__('add_two_ints_server')

        # 서비스 서버 생성: (서비스 타입, 서비스 이름, 요청 처리 콜백)
        self.srv = self.create_service(
            AddTwoInts, '/see2pick/add_two_ints', self.handle_add)

        self.get_logger().info('서비스 시작: /see2pick/add_two_ints')

    def handle_add(self, request, response):
        """
        요청이 올 때마다 호출된다.

        request  : 클라이언트가 보낸 값 (request.a, request.b)
        response : 비어 있는 응답 객체. 값을 채워서 return 하면 클라이언트에게 전달된다.
        """
        response.sum = request.a + request.b
        self.get_logger().info(f'요청 a={request.a}, b={request.b} -> 응답 sum={response.sum}')
        return response


def main(args=None):
    """ros2 run이 호출하는 진입점."""
    rclpy.init(args=args)
    node = AddTwoIntsServer()
    try:
        rclpy.spin(node)            # 요청이 올 때까지 기다렸다가 handle_add 실행
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
