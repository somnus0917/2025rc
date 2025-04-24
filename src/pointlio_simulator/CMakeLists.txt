cmake_minimum_required(VERSION 3.0.2)
project(pointlio_simulator)

find_package(catkin REQUIRED COMPONENTS
  rospy
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2_ros
  std_msgs
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(PROGRAMS
  scripts/pointlio_simulator.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)