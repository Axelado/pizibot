cmake_minimum_required(VERSION 3.8)
project(pizibot_hardware)

# Compiler options
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(action_msgs REQUIRED)

install(DIRECTORY param launch rviz
        DESTINATION share/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
        scripts/esp32cam_stream_getter.py
        scripts/lidar_motor_node.py
        DESTINATION lib/${PROJECT_NAME})

add_executable(lcd_display_node
  src/lcd_display_node.cpp
  src/lcd_i2c.cpp
)

target_include_directories(lcd_display_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(lcd_display_node PUBLIC cxx_std_17)

ament_target_dependencies(lcd_display_node
  rclcpp
  std_msgs
  std_srvs
)

add_executable(robot_status_node
  src/robot_status_node.cpp
)

target_compile_features(robot_status_node PUBLIC cxx_std_17)

ament_target_dependencies(robot_status_node
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  action_msgs
)

install(TARGETS lcd_display_node robot_status_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
