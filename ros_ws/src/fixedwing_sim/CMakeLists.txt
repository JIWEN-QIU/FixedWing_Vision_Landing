cmake_minimum_required(VERSION 3.0.2)
project(fixedwing_sim)

find_package(catkin REQUIRED COMPONENTS
  gazebo_msgs
  geometry_msgs
  mavros_msgs
  std_msgs
  std_srvs
  rospy
)

catkin_package()

catkin_install_python(PROGRAMS
  compat/runway_ground_motion_assist.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
