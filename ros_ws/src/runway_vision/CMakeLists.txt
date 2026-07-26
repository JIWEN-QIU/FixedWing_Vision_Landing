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
  scripts/runway_vision_launcher.py
  scripts/runway_vision_node.py
  scripts/runway_inference.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch models
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

# ``runway_inference.py`` is a preserved Phase 1 artifact and resolves the
# bundle relative to the executable directory.  Keep that installed layout
# without changing its source, while the share copy supports launch defaults.
install(DIRECTORY models/
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}/../models
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)
