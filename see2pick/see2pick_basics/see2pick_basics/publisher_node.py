"""
퍼블리셔(Publisher) 예제 노드.

- 노드(node): ROS 2에서 실행되는 하나의 프로그램 단위. 여기서는 'greeting_publisher'.
- 토픽(topic): 노드끼리 메시지를 주고받는 이름 붙은 통로. 여기서는 '/see2pick/greeting'.
- 퍼블리셔는 토픽에 메시지를 "보내기만" 한다. 누가 받는지는 신경 쓰지 않는다.

실행:  ros2 run see2pick_basics publisher
확인:  ros2 topic echo /see2pick/greeting
"""

import rclpy                        # ROS 2의 Python 클라이언트 라이브러리
from rclpy.node import Node         # 모든 노드는 Node 클래스를 상속해서 만든다
from std_msgs.msg import String     # 표준 메시지 타입: 문자열 하나(data)를 담는다


class GreetingPublisher(Node):
    """일정 주기로 문자열 메시지를 토픽에 보내는 노드."""

    def __init__(self):
        # 부모(Node) 생성자에 노드 이름을 넘긴다. `ros2 node list`에 이 이름이 보인다.
        super().__init__('greeting_publisher')

        # 파라미터(parameter): 실행할 때 바꿀 수 있는 설정값.
        #   예) ros2 run see2pick_basics publisher --ros-args -p rate_hz:=5.0
        self.declare_parameter('rate_hz', 2.0)
        rate_hz = self.get_parameter('rate_hz').get_parameter_value().double_value

        # 퍼블리셔 생성: (메시지 타입, 토픽 이름, 큐 크기)
        # 큐 크기 10 = 받는 쪽이 느릴 때 최대 10개까지 쌓아 둔다.
        self.publisher_ = self.create_publisher(String, '/see2pick/greeting', 10)

        # 타이머: (주기[초], 콜백 함수). 주기마다 timer_callback이 호출된다.
        self.timer = self.create_timer(1.0 / rate_hz, self.timer_callback)
        self.count = 0

        self.get_logger().info(f'퍼블리셔 시작: /see2pick/greeting @ {rate_hz} Hz')

    def timer_callback(self):
        """타이머가 울릴 때마다 메시지 하나를 만들어 보낸다."""
        msg = String()
        msg.data = f'hello from see2pick #{self.count}'
        self.publisher_.publish(msg)            # 실제로 토픽에 보내는 부분
        self.get_logger().info(f'보냄: "{msg.data}"')
        self.count += 1


def main(args=None):
    """ros2 run이 호출하는 진입점(setup.py의 entry_points에 등록됨)."""
    rclpy.init(args=args)           # ROS 2 통신 초기화 (프로그램당 한 번)
    node = GreetingPublisher()
    try:
        # spin: 노드를 계속 살려 두면서 타이머·수신 같은 이벤트가 오면 콜백을 실행한다.
        rclpy.spin(node)
    except KeyboardInterrupt:       # Ctrl+C로 종료할 때 오류 메시지 없이 끝내기
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
