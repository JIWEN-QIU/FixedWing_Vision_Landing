cmake_minimum_required(VERSION 3.0.2)
project(px4_interface)

find_package(catkin REQUIRED COMPONENTS
  std_msgs
  rospy
)

catkin_package()

