cmake_minimum_required(VERSION 3.8)
project(ominav_sensors)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)

include_directories(include)

add_executable(sensor_monitor_node src/sensor_monitor_node.cpp)
ament_target_dependencies(sensor_monitor_node
  rclcpp sensor_msgs nav_msgs diagnostic_msgs
)

install(TARGETS sensor_monitor_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_sensor_validator test/test_sensor_validator.cpp)
  target_include_directories(test_sensor_validator PUBLIC include)
endif()

ament_package()
