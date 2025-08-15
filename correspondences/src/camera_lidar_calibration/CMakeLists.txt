cmake_minimum_required(VERSION 3.0.2)
project(camera_lidar_calibration)

## Compile as C++14
add_compile_options(-std=c++14)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  sensor_msgs
  geometry_msgs
  cv_bridge
  image_transport
  pcl_conversions
  pcl_ros
  tf2
  tf2_ros
  tf2_eigen
  dynamic_reconfigure
)

## Find PCL
find_package(PCL REQUIRED)

## Find OpenCV
find_package(OpenCV REQUIRED)

## Find Eigen3
find_package(Eigen3 REQUIRED)

## Generate dynamic reconfigure parameters
generate_dynamic_reconfigure_options(
  cfg/Calibration.cfg
)

## Catkin package configuration
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS 
    roscpp 
    rospy 
    std_msgs 
    sensor_msgs
    geometry_msgs
    cv_bridge
    image_transport
    pcl_conversions
    pcl_ros
    tf2
    tf2_ros
    tf2_eigen
    dynamic_reconfigure
  DEPENDS 
    PCL
    OpenCV
    Eigen3
)

## Include directories
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

## Add PCL definitions
add_definitions(${PCL_DEFINITIONS})

## Library
add_library(${PROJECT_NAME}
  src/camera_lidar_calibration.cpp
)

## Add dependencies
add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Target link libraries for library
target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
)

## Executable
add_executable(${PROJECT_NAME}_node 
  src/camera_lidar_calibration_node.cpp
)

## Add dependencies for executable
add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Target link libraries for executable
target_link_libraries(${PROJECT_NAME}_node
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
)

# ## Install targets
# install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_node
#   ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

# ## Install header files
# install(DIRECTORY include/${PROJECT_NAME}/
#   DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
#   FILES_MATCHING PATTERN "*.h"
# )

# ## Install launch files
# install(DIRECTORY launch/
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
#   FILES_MATCHING PATTERN "*.launch"
# )

# ## Install config files
# install(DIRECTORY config/
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
#   FILES_MATCHING PATTERN "*.yaml"
# )

# ## Install rviz files
# install(DIRECTORY rviz/
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/rviz
#   FILES_MATCHING PATTERN "*.rviz"
# )