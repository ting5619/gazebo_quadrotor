cmake_minimum_required(VERSION 3.8)
project(quad_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ros_gz_sim REQUIRED)

install(
  DIRECTORY launch worlds config
  DESTINATION share/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  quad_bringup/wrench_smoke_test.py
  RENAME wrench_smoke_test
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  quad_bringup/wrench_input_pub.py
  RENAME wrench_input_pub
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  quad_bringup/wrench_verify.py
  RENAME wrench_verify
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()