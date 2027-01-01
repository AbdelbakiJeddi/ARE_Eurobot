cmake_minimum_required(VERSION 3.8)
project(myrobot_panel)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(
  DIRECTORY web
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  ${PROJECT_NAME}/panel_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
