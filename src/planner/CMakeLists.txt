cmake_minimum_required(VERSION 3.8)
project(heha_planner)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)
find_package(octomap REQUIRED)
set(DEPENDENCIES geometry_msgs nav_msgs octomap_msgs rclcpp sensor_msgs visualization_msgs)
foreach(dependency ${DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

add_executable(planner_node
  src/frontiers.cpp src/map.cpp src/planner_node.cpp src/rch.cpp src/roadmap.cpp src/terrain.cpp
  src/tsp.cpp)
target_compile_features(planner_node PUBLIC cxx_std_17)
target_compile_options(planner_node PRIVATE -Wall -Wextra)
target_include_directories(planner_node PRIVATE include ${OCTOMAP_INCLUDE_DIRS})
target_link_libraries(planner_node Eigen3::Eigen OpenMP::OpenMP_CXX ${OCTOMAP_LIBRARIES})
ament_target_dependencies(planner_node ${DEPENDENCIES})

add_executable(waypoint_converter src/waypoint_converter.cpp)
target_compile_features(waypoint_converter PUBLIC cxx_std_17)
target_compile_options(waypoint_converter PRIVATE -Wall -Wextra)
target_link_libraries(waypoint_converter Eigen3::Eigen)
ament_target_dependencies(waypoint_converter geometry_msgs nav_msgs rclcpp)

install(TARGETS planner_node waypoint_converter DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
