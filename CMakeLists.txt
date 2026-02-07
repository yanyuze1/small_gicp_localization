cmake_minimum_required(VERSION 3.8)
project(small_gicp_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 依赖查找
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(small_gicp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# 包含目录
include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)

# 节点可执行文件
add_executable(small_gicp_localization_node
  src/small_gicp_localization.cpp
)
ament_target_dependencies(small_gicp_localization_node
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2_ros
  geometry_msgs
  tf2_geometry_msgs
  pcl_conversions
  pcl_ros
)
target_link_libraries(small_gicp_localization_node
  small_gicp::small_gicp
  ${PCL_LIBRARIES}
)

# 安装
install(TARGETS
  small_gicp_localization_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch rviz2
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package()
