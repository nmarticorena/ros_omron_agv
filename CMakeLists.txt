cmake_minimum_required(VERSION 3.20)
project(omron_agv)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(libaria REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/MoveBase.action"
  "msg/Omron.msg"
  "srv/DockRequest.srv"
  DEPENDENCIES action_msgs geometry_msgs)
rosidl_get_typesupport_target(omron_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)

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

add_executable(robot_status_node src/robot_status.cpp)
target_link_libraries(robot_status_node PRIVATE
  libaria::ArNetworking
  libaria::Aria
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${omron_typesupport})

add_executable(speech_node src/omron_speech_node.cpp)
target_link_libraries(speech_node PRIVATE
  libaria::ArNetworking
  libaria::Aria
  rclcpp::rclcpp
  ${std_msgs_TARGETS})

install(TARGETS omron_laser_node map_node robot_status_node speech_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.launch.py"
)
install(FILES rviz/omron.rviz DESTINATION share/${PROJECT_NAME}/rviz)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
