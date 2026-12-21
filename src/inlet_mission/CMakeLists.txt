cmake_minimum_required(VERSION 3.0.2)
project(inlet_mission)
find_package(catkin REQUIRED COMPONENTS inlet_vision)
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS scripts/inlet_task.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
