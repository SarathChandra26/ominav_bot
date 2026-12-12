cmake_minimum_required(VERSION 3.8)
project(ominav_localization)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)

add_executable(localization_evaluator_node src/localization_evaluator_node.cpp)
ament_target_dependencies(localization_evaluator_node rclcpp nav_msgs)

install(TARGETS localization_evaluator_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
