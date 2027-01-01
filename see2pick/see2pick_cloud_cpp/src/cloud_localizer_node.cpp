// C5. cloud_localizer_cpp: 구독·발행·파라미터만 있는 뼈대. 처리부(콜백 안)는 직접 쓴다.
//
// 입력:  /camera_rgbd/depth_image (sensor_msgs/Image, 32FC1), /camera_rgbd/camera_info
// 출력:  /cube_estimates_cpp (vision_msgs/Detection3DArray, frame world)
// 같은 일을 하는 Python 노드: see2pick_perception pointcloud_localizer (/cube_estimates_pc)
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include "see2pick_cloud_cpp/cloud.hpp"

class CloudLocalizerCpp : public rclcpp::Node
{
public:
  CloudLocalizerCpp()
  : Node("cloud_localizer_cpp")
  {
    // 기본값은 Python 기준 구현(pointcloud.DEFAULTS)과 같다.
    z_min_ = declare_parameter("z_min", 0.1);
    z_max_ = declare_parameter("z_max", 2.0);
    leaf_ = declare_parameter("leaf", 0.003);
    plane_thresh_ = declare_parameter("plane_thresh", 0.004);
    plane_iters_ = declare_parameter("plane_iters", 100);
    cluster_tol_ = declare_parameter("cluster_tol", 0.008);
    min_cluster_ = declare_parameter("min_cluster", 5);
    world_frame_ = declare_parameter("world_frame", std::string("world"));

    pub_ = create_publisher<vision_msgs::msg::Detection3DArray>("/cube_estimates_cpp", 10);
    sub_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera_rgbd/camera_info", 10,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {info_ = msg;});
    sub_depth_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera_rgbd/depth_image", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {onDepth(msg);});
  }

private:
  void onDepth(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    if (!info_) {
      return;
    }
    // TODO(jun): C5 처리부
    (void)msg;
  }

  double z_min_, z_max_, leaf_, plane_thresh_, cluster_tol_;
  int64_t plane_iters_, min_cluster_;
  std::string world_frame_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudLocalizerCpp>());
  rclcpp::shutdown();
  return 0;
}
