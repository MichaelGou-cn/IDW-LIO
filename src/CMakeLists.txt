cmake_minimum_required(VERSION 3.16)
project(IDW_LIO_Workspace)

# Resolve Catkin from the sourced ROS environment.
set(CATKIN_TOPLEVEL TRUE)
set(CATKIN_TOPLEVEL_FIND_PACKAGE TRUE)
find_package(catkin CONFIG REQUIRED NO_POLICY_SCOPE)
unset(CATKIN_TOPLEVEL_FIND_PACKAGE)

catkin_workspace()
