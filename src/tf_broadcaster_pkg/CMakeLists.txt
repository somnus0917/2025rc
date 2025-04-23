cmake_minimum_required(VERSION 3.0.2)
project(tf_broadcaster_pkg)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  roscpp
  std_msgs
  tf2
  tf2_ros
)

include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)


add_executable(tf_broadcaster_node src/tf_broadcaster_node.cpp)
target_link_libraries(tf_broadcaster_node ${catkin_LIBRARIES})
add_dependencies(tf_broadcaster_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})