cmake_minimum_required(VERSION 3.0.2)
project(px4_interface)

find_package(catkin REQUIRED COMPONENTS
  std_msgs
  rospy
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/semantic_adapter.py
  scripts/ground_alignment_mavlink.py
  scripts/ground_alignment_bridge.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
