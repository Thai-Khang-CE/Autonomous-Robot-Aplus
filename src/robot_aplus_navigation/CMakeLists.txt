cmake_minimum_required(VERSION 3.16)

project(robot_aplus_navigation)

find_package(ament_cmake REQUIRED)

install(
    DIRECTORY
        config
        maps
    DESTINATION
        share/${PROJECT_NAME}
    PATTERN "__pycache__" EXCLUDE
    PATTERN "*.pyc" EXCLUDE
)

ament_package()
