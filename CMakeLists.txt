cmake_minimum_required(VERSION 3.5)
project(ros2_omron_agv)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(libaria REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(angles REQUIRED)
find_package(nav_msgs REQUIRED)
# find_package(tf REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(rosidl_default_generators REQUIRED)
find_package(Boost REQUIRED COMPONENTS thread)

# find_package(catkin REQUIRED COMPONENTS
#   actionlib
#   actionlib_msgs
#   move_base_msgs
# 	std_srvs
# 	message_generation
# )

set(msg_files
  "msg/Omron.msg"
)

# add_service_files(
#   FILES
#   DockRequest.srv
# )

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  DEPENDENCIES std_msgs
)

###########
## Build ##
###########

include_directories(include ${Boost_INCLUDE_DIRS} ${libaria_LIBRARIES})

add_executable(omron_laser_node src/laser_node.cpp)
# add_dependencies(omron_laser_node ros_omron_agv_generate_messages_cpp)

# add_executable(robot_status_node src/robot_status.cpp)
# add_dependencies(robot_status_node ros_omron_agv_generate_messages_cpp)

add_executable(map_node src/map_server.cpp)
# add_dependencies(map_node ros_omron_agv_generate_messages_cpp)

ament_target_dependencies(omron_laser_node
  libaria
  sensor_msgs
  rclcpp
  std_msgs)

ament_target_dependencies(map_node
  libaria
  angles
  rclcpp
  nav_msgs
  sensor_msgs
  tf2
  tf2_ros)

# target_link_libraries(omron_laser_node )
target_link_libraries(omron_laser_node libaria::ArNetworking libaria::Aria)
target_link_libraries(map_node libaria::Aria libaria::ArNetworking)

#############
## Install ##
#############

# install(TARGETS omron_laser_node robot_status_node map_node
#    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

# install(DIRECTORY launch rviz docs
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
# )

install(TARGETS omron_laser_node map_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
