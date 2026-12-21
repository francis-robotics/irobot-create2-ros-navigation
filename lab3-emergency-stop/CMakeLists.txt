##################################################################################
#
# Customize this file  by replacing foyedira with your Andrew ID:
# there are seven replacements to be made.
#
# Make sure you have done the following:
#
# - placed the lab3 package in ~/workspace/ros/src
#   and that you use this make file in that package
#
# - the input file goToPoseCreateInput.txt and the parameter file parameters.txt
#   are in the data subdirectory of the package
#
# - renamed the interface file foyedira.h in the include/lab3 subdirectory
#
# - renamed the application source file foyediraApplication.cpp
#   and the implementation source file  foyediraImplementation.cpp
#   in the src subdirectory
#
##################################################################################
cmake_minimum_required(VERSION 3.0.2)
project(lab3)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  roslib
  geometry_msgs
  nav_msgs
  create_msgs  # Lab 3 TODO 1
)

catkin_package()

include_directories(${catkin_INCLUDE_DIRS} include)

# Install data files
install(DIRECTORY data/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/data)

add_executable       (${PROJECT_NAME}_foyedira src/foyediraImplementation.cpp src/foyediraApplication.cpp)
set_target_properties(${PROJECT_NAME}_foyedira PROPERTIES OUTPUT_NAME foyedira PREFIX "")
target_link_libraries(${PROJECT_NAME}_foyedira ${catkin_LIBRARIES})
add_dependencies     (${PROJECT_NAME}_foyedira ${catkin_EXPORTED_TARGETS})  # build message headers first
