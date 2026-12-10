cmake_minimum_required(VERSION 3.20)
project(omron_agv)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(libaria REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} "msg/Omron.msg")

add_executable(omron_laser_node src/laser_node.cpp)
target_link_libraries(omron_laser_node PRIVATE
  libaria::ArNetworking
  libaria::Aria
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS})

add_executable(map_node src/map_server.cpp)
target_link_libraries(map_node PRIVATE
  libaria::ArNetworking
  libaria::Aria
  rclcpp::rclcpp
  ${nav_msgs_TARGETS})

install(TARGETS omron_laser_node map_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
