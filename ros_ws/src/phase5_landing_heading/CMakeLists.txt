cmake_minimum_required(VERSION 3.0.2)
project(phase5_landing_heading)

find_package(catkin REQUIRED COMPONENTS
  std_msgs
  rospy
)

catkin_package()

if(CATKIN_ENABLE_TESTING)
  # Only the pure decision module is registered here: it needs no ROS runtime.
  # The file/launch contract suites are executed directly by the Phase 5 gate.
  catkin_add_nosetests(tests/test_phase5_heading_gate.py)
endif()

catkin_install_python(PROGRAMS
  scripts/phase5_chain_evidence_recorder.py
  scripts/phase5_heading_gate.py
  scripts/phase5_runway_vision_launcher.py
  scripts/phase5_vision_lifecycle.py
  scripts/phase5_landing_heading_gate.py
  scripts/phase5_landing_heading_bridge.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
