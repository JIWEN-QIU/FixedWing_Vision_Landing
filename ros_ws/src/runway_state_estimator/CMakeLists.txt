cmake_minimum_required(VERSION 3.0.2)
project(runway_state_estimator)

find_package(catkin REQUIRED COMPONENTS
  std_msgs
  rospy
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/runway_state.py
  scripts/runway_state_estimation.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
