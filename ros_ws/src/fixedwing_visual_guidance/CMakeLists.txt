cmake_minimum_required(VERSION 3.0.2)
project(fixedwing_visual_guidance)

find_package(catkin REQUIRED COMPONENTS
  std_msgs
  rospy
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/runway_clean_controller.py
  scripts/takeoff_heading_guidance.py
  scripts/takeoff_heading_guidance_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
