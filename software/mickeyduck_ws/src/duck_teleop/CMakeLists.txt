cmake_minimum_required(VERSION 3.8)
project(duck_teleop)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/keyboard_client DESTINATION lib/${PROJECT_NAME})
ament_package()
