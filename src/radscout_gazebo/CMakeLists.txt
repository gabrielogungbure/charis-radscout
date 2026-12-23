cmake_minimum_required(VERSION 3.8)
project(radscout_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/spawn_paused.py DESTINATION lib/${PROJECT_NAME})

ament_package()
