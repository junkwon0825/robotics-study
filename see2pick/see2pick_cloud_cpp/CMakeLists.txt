cmake_minimum_required(VERSION 3.8)
project(see2pick_cloud_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

# C1~C4: 점군 처리 함수 (ROS 없음, Eigen만)
add_library(cloud_core SHARED src/cloud_core.cpp)
target_include_directories(cloud_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(cloud_core PUBLIC Eigen3::Eigen)

# C5: rclcpp 노드 뼈대
add_executable(cloud_localizer_cpp src/cloud_localizer_node.cpp)
target_link_libraries(cloud_localizer_cpp cloud_core rclcpp::rclcpp
  ${sensor_msgs_TARGETS} ${vision_msgs_TARGETS})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS cloud_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS cloud_localizer_cpp DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # 과제 시험: 구현 전에는 실패한다(의도). scripts/ci.sh는 이 패키지를 아직 빌드·시험하지 않는다.
  # FRAMES_DIR: Python 기준 구현과 같은 입력 프레임(docs/data/3d_vision/frames)
  ament_add_gtest(test_cloud_core test/test_cloud_core.cpp
    ENV FRAMES_DIR=${CMAKE_CURRENT_SOURCE_DIR}/../docs/data/3d_vision/frames)
  target_link_libraries(test_cloud_core cloud_core)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)
ament_package()
