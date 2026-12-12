cmake_minimum_required(VERSION 3.8)
project(ominav_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)

include_directories(include)

add_executable(diff_drive_controller_node src/diff_drive_controller_node.cpp)
ament_target_dependencies(diff_drive_controller_node
  rclcpp geometry_msgs nav_msgs std_msgs
)

install(TARGETS diff_drive_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_diff_drive_kinematics test/test_diff_drive_kinematics.cpp)
  target_include_directories(test_diff_drive_kinematics PUBLIC include)
endif()

ament_package()
