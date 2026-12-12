cmake_minimum_required(VERSION 3.16)

project(robot_aplus_navigation)

find_package(ament_cmake REQUIRED)

install(
    DIRECTORY
        config
        launch
        maps
        test
    DESTINATION
        share/${PROJECT_NAME}
    PATTERN "__pycache__" EXCLUDE
    PATTERN "*.pyc" EXCLUDE
)

if(BUILD_TESTING)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(test_navigation_unit test/test_navigation_unit.py)
endif()

ament_package()
