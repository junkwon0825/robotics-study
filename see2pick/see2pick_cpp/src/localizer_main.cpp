// 단독 실행: ros2 run see2pick_cpp localizer_cpp [--ros-args -p autostart:=true]
// autostart false(기본)면 unconfigured로 기다린다 → ros2 lifecycle set /localizer_cpp configure ...
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "see2pick_cpp/localizer_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<see2pick_cpp::LocalizerNode>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
