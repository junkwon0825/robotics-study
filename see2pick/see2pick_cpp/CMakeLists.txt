cmake_minimum_required(VERSION 3.8)
project(see2pick_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)

# 계산 부분(ROS 없음)
add_library(localizer_core SHARED src/localizer_core.cpp)
target_include_directories(localizer_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(localizer_core PUBLIC Eigen3::Eigen)

# lifecycle localizer: component 라이브러리 + 단독 실행 파일
add_library(localizer_component SHARED src/localizer_node.cpp)
target_link_libraries(localizer_component PUBLIC localizer_core
  rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle rclcpp_components::component
  ${lifecycle_msgs_TARGETS} ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS}
  ${vision_msgs_TARGETS} ${visualization_msgs_TARGETS} tf2::tf2 tf2_ros::tf2_ros)
rclcpp_components_register_nodes(localizer_component "see2pick_cpp::LocalizerNode")

add_executable(localizer_cpp src/localizer_main.cpp)
target_link_libraries(localizer_cpp localizer_component)

# 지연 측정기 component
add_library(latency_driver_component SHARED src/latency_driver.cpp)
target_link_libraries(latency_driver_component PUBLIC
  rclcpp::rclcpp rclcpp_components::component ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS} ${vision_msgs_TARGETS} tf2::tf2 tf2_ros::tf2_ros)
rclcpp_components_register_node(latency_driver_component
  PLUGIN "see2pick_cpp::LatencyDriver" EXECUTABLE latency_driver)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS localizer_core localizer_component latency_driver_component
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS localizer_cpp DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Python localizer와의 동등성: 녹화 bag의 실제 입력 + Python 출력(golden)과 비교
  ament_add_gtest(test_localizer_core test/test_localizer_core.cpp
    ENV GOLDEN_CSV=${CMAKE_CURRENT_SOURCE_DIR}/test/data/golden_py.csv)
  target_link_libraries(test_localizer_core localizer_core)
  # lifecycle 전이와 활성 상태에 따른 출력.
  # 이 시험은 /cube_estimates를 실제로 발행하므로, 병렬로 도는 다른 패키지 시험(예: see2pick_manipulation
  # 액션 서버 launch_testing)과 섞이지 않게 DDS 도메인을 따로 쓴다(2026-12-23 CI에서 간섭 확인).
  ament_add_gtest(test_localizer_lifecycle test/test_localizer_lifecycle.cpp TIMEOUT 60
    ENV ROS_DOMAIN_ID=73)
  target_link_libraries(test_localizer_lifecycle localizer_component)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_lifecycle rclcpp_components sensor_msgs vision_msgs
  visualization_msgs tf2 tf2_ros Eigen3)
ament_package()
