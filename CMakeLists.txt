cmake_minimum_required(VERSION 3.8)
project(test_robot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find the dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

#install python modules
ament_python_install_package(${PROJECT_NAME})

#install python exectables
install(PROGRAMS
  test_robot/gps_to_xy_converter.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME gps_to_xy_converter
)
install(PROGRAMS
  test_robot/robot_navigator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME robot_navigator
)

#install launch file

install(DIRECTORY
  launch/
  DESTINATION share/${PROJECT_NAME}/launch
)
install(DIRECTORY
  urdf/
  DESTINATION share/${PROJECT_NAME}/urdf
)
install(DIRECTORY
  worlds/
  DESTINATION share/${PROJECT_NAME}/worlds
)
ament_package()
