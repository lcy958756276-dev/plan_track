cmake_minimum_required(VERSION 3.0.2)
project(double_nmpc_controller)

# Only the NLopt C API is needed. Older Jetson images may lack NLoptConfig.cmake.
find_path(NLOPT_INCLUDE_DIR nlopt.h)
find_library(NLOPT_LIBRARY NAMES nlopt)
if(NOT NLOPT_INCLUDE_DIR OR NOT NLOPT_LIBRARY)
  message(FATAL_ERROR "NLopt C library missing. Install libnlopt-dev and rerun catkin_make --force-cmake")
endif()
find_package(Threads REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  costmap_2d
  geometry_msgs
  nav_core
  nav_msgs
  pluginlib
  roscpp
  std_msgs
  tf2_geometry_msgs
  tf2_ros
  base_local_planner
  controller
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS controller costmap_2d geometry_msgs nav_core nav_msgs pluginlib roscpp std_msgs tf2_geometry_msgs tf2_ros base_local_planner
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${NLOPT_INCLUDE_DIR}
)

add_library(${PROJECT_NAME}
  src/double_nmpc_controller.cpp
)

target_link_libraries(${PROJECT_NAME}
  ${NLOPT_LIBRARY}
  ${CMAKE_THREAD_LIBS_INIT}
  ${catkin_LIBRARIES}
)

if(CATKIN_ENABLE_TESTING)
  add_executable(double_nmpc_terminal_test test/terminal_prediction_test.cpp)
  target_link_libraries(double_nmpc_terminal_test ${NLOPT_LIBRARY})
  add_test(NAME double_nmpc_terminal_prediction COMMAND double_nmpc_terminal_test)
endif()
