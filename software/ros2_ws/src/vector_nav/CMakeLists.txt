cmake_minimum_required(VERSION 3.16)
project(vector_nav)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/waypoints.py scripts/obstacles.py scripts/map_goal.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_follower test/test_follower.py)
  ament_add_pytest_test(test_planner test/test_planner.py)
  ament_add_pytest_test(test_obstacles test/test_obstacles.py)
endif()

ament_package()
