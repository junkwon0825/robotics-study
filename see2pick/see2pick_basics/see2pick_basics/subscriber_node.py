"""
서브스크라이버(Subscriber) 예제 노드.

- 서브스크라이버는 토픽을 "구독"해서, 메시지가 올 때마다 콜백 함수를 실행한다.
- 퍼블리셔와 서브스크라이버는 서로를 직접 알지 못한다. 토픽 이름과 메시지 타입만 맞으면
  ROS 2(DDS)가 자동으로 연결해 준다.

실행:  ros2 run see2pick_basics subscriber
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class GreetingSubscriber(Node):
    """'/see2pick/greeting' 토픽을 받아서 로그로 출력하는 노드."""

    def __init__(self):
        super().__init__('greeting_subscriber')

        # 서브스크라이버 생성: (메시지 타입, 토픽 이름, 콜백, 큐 크기)
        # 퍼블리셔와 토픽 이름·타입이 같아야 연결된다.
        self.subscription = self.create_subscription(
            String,
            '/see2pick/greeting',
            self.listener_callback,
            10)
        self.received = 0

        self.get_logger().info('서브스크라이버 시작: /see2pick/greeting 대기 중')

    def listener_callback(self, msg):
        """메시지가 도착할 때마다 호출된다. msg는 String 타입(msg.data에 문자열)."""
        self.received += 1
        self.get_logger().info(f'받음({self.received}): "{msg.data}"')


def main(args=None):
    """ros2 run이 호출하는 진입점."""
    rclpy.init(args=args)
    node = GreetingSubscriber()
    try:
        rclpy.spin(node)            # 메시지가 올 때까지 기다렸다가 콜백 실행을 반복
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
