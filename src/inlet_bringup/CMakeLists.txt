cmake_minimum_required(VERSION 3.0.2)
project(inlet_bringup)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS scripts/sitl_station.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch worlds config models DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
