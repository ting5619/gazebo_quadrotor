cmake_minimum_required(VERSION 3.8)
project(quad_controller)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(quad_control REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/adrc_controller.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  controller_interface pluginlib rclcpp rclcpp_lifecycle geometry_msgs quad_control
)

pluginlib_export_plugin_description_file(controller_interface plugins.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include DESTINATION include)
install(FILES plugins.xml DESTINATION share/${PROJECT_NAME})

ament_package()