cmake_minimum_required(VERSION 3.8)
project(ocean_sim2sim_follow)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Drone follows the boat by the deck AprilTag with its own camera (sim only, docs/tag_follow.md): camera on the drone
# model, tag detection + boat filter + follow target node, offline checks, wind / follow evaluation runs
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/tag_follow_node.py
  scripts/check_follow.py
  scripts/follow_eval.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
