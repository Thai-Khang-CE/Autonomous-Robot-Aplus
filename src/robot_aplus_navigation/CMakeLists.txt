cmake_minimum_required(VERSION 3.16)

project(robot_aplus_navigation)

find_package(ament_cmake REQUIRED)

install(
    DIRECTORY
        config
        launch
        rviz
        maps
        tools
        test
    DESTINATION
        share/${PROJECT_NAME}
    PATTERN "__pycache__" EXCLUDE
    PATTERN "*.pyc" EXCLUDE
)

install(
    PROGRAMS
        tools/planning_goal.py
        tools/initialize_amcl.py
    DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(test_navigation_unit test/test_navigation_unit.py)
endif()

ament_package()
