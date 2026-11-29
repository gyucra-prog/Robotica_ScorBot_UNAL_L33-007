cmake_minimum_required(VERSION 3.8)
project(scorbot_simulation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    urdf
    meshes
    launch
    config
    worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts_paneles/scorbot_panel.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
