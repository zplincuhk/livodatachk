cmake_minimum_required(VERSION 3.0.2)
project(livodatachk)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  image_transport
  mavros_msgs
  pcl_conversions
  pcl_ros
  roscpp
  sensor_msgs
)

set(LIVODATACHK_ARM_OPENCV_DIR
  "/opt/opencv-4.2/lib/aarch64-linux-gnu/cmake/opencv4")
if(NOT OpenCV_DIR AND
   EXISTS "${LIVODATACHK_ARM_OPENCV_DIR}/OpenCVConfig.cmake")
  set(OpenCV_DIR "${LIVODATACHK_ARM_OPENCV_DIR}")
endif()
find_package(OpenCV 4.2 EXACT REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)

list(REMOVE_ITEM catkin_INCLUDE_DIRS "/usr/include/opencv4")

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS
    cv_bridge
    image_transport
    mavros_msgs
    pcl_conversions
    pcl_ros
    roscpp
    sensor_msgs
)

include_directories(BEFORE ${OpenCV_INCLUDE_DIRS})
include_directories(include ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})

add_executable(livodatachk_node src/livodatachk_node.cpp)
add_dependencies(livodatachk_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(livodatachk_node ${catkin_LIBRARIES} ${OpenCV_LIBRARIES} ${PCL_LIBRARIES})

install(TARGETS livodatachk_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
