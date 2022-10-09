cmake_minimum_required(VERSION 2.8.3)

# include($ENV{ROS_ROOT}/core/rosbuild/rosbuild.cmake)

project(travel_area_dect)
set(CMAKE_CXX_FLAGS "-std=c++0x ${CMAKE_CXX_FLAGS} -O3")

set(CMAKE_INCLUDE_CURRENT_DIR ON)

find_package(catkin REQUIRED COMPONENTS roscpp std_msgs rospy pcl_ros cv_bridge image_transport image_geometry)

# pcl
find_package(PCL REQUIRED)

# opencv
find_package(OpenCV REQUIRED)
include_directories(
  include ${catkin_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})

include_directories(
  include ${catkin_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})

include_directories(${catkin_INCLUDE_DIRS}
                    ${catkin_LIBRARIES})

# catkin_package
catkin_package(
  INCLUDE_DIRS include
)

add_executable(DAdect_main
  src/travel_area_dect.cpp
  src/main.cpp
  src/common_function.cpp
  src/triangulation_2d.cpp
)
target_link_libraries(DAdect_main 
${catkin_LIBRARIES}
# ${travel_area_dect}
)
add_dependencies(DAdect_main ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})


# add_library(common_include
#   include/curb_dect/common_include.h
# )
# add_dependencies(common_include ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
# target_link_libraries(common_include
#   ${catkin_LIBRARIES}
# )

# add_library(travel_area_dect
#   include/travel_area_dect/travel_area_dect.h
# )
# add_dependencies(travel_area_dect ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
# target_link_libraries(travel_area_dect
#   ${catkin_LIBRARIES}
# )
