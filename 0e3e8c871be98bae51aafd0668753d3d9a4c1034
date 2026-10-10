cmake_minimum_required(VERSION 3.0.2)
project(bringup)

find_package(catkin REQUIRED COMPONENTS
  gazebo_msgs
  rospy
  std_srvs
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/set_phase1_baseline_pose.py
  scripts/phase3_alignment_oracle.py
  scripts/phase3_runway_vision_launcher.py
  scripts/start_phase3_ground_alignment_sitl.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(PROGRAMS
  scripts/start_phase3_ground_alignment_sitl.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
