cmake_minimum_required(VERSION 3.8)
project(myrobot_nav_studio)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch web
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/nav_studio_server.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
