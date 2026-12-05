cmake_minimum_required(VERSION 3.8)
project(heha_simulator)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/drone_sim.py scripts/show_robots.py scripts/tf_merge.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
