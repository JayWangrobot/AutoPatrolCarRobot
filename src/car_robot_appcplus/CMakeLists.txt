cmake_minimum_required(VERSION 3.8)
project(car_robot_appcplus)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
# 添加 tf_listener 可执行文件
add_executable(tf_listener src/tf_listener.cpp)
ament_target_dependencies(tf_listener
  rclcpp
  tf2
  tf2_ros
  geometry_msgs
)

# 添加 nav_to_pose 可执行文件
add_executable(nav_to_pose src/nav_to_pose.cpp)
ament_target_dependencies(nav_to_pose
  rclcpp
  rclcpp_action
  geometry_msgs
  nav2_msgs
)
# 添加 waypoint_navigation 可执行文件
add_executable(waypoint_navigation src/waypoint_navigation.cpp)
ament_target_dependencies(waypoint_navigation
  rclcpp
  rclcpp_action
  geometry_msgs
  nav2_msgs
)
# 安装可执行文件
install(TARGETS
  tf_listener
  nav_to_pose
  waypoint_navigation
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
