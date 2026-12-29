cmake_minimum_required(VERSION 3.14.4)
project(mapviz_example)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS ${PROJECT_NAME}/simulated_car.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.launch.py"
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_loop test/test_loop.py)
  ament_add_pytest_test(test_lidar test/test_lidar.py)
  ament_add_pytest_test(test_simulated_car test/test_simulated_car.py)
endif()

ament_package()
