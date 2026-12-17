cmake_minimum_required(VERSION 3.16)

project(robot_aplus_navigation)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_msgs REQUIRED)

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
        tools/global_planner/compare_planners.py
    DESTINATION lib/${PROJECT_NAME}
)

add_executable(tf_owners test/tf_owners.cpp)
target_compile_features(tf_owners PRIVATE cxx_std_17)
ament_target_dependencies(tf_owners rclcpp tf2_msgs)
install(TARGETS tf_owners DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(test_navigation_unit test/test_navigation_unit.py)
    ament_add_pytest_test(test_local_benchmark test/test_local_benchmark.py)
    ament_add_pytest_test(test_global_benchmark test/test_global_benchmark.py)
endif()

ament_package()
