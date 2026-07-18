cmake_minimum_required(VERSION 3.0.2)
project(runway_vision)

find_package(catkin REQUIRED COMPONENTS
  sensor_msgs
  std_msgs
  cv_bridge
  rospy
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/runway_vision_node.py
  scripts/runway_inference.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
