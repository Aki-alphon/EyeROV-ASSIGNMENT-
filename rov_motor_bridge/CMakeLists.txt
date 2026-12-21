cmake_minimum_required(VERSION 3.8)
project(rov_motor_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

include_directories(include)

add_library(motor_firmware_sim
  src/motor_firmware_simulator.cpp
)
target_include_directories(motor_firmware_sim PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(motor_bridge_node
  src/motor_bridge_node.cpp
)
target_link_libraries(motor_bridge_node motor_firmware_sim)
ament_target_dependencies(motor_bridge_node
  rclcpp
  geometry_msgs
  std_msgs
)

install(TARGETS
  motor_firmware_sim
  motor_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motor_firmware_sim
    test/test_motor_firmware_sim.cpp
  )
  target_link_libraries(test_motor_firmware_sim motor_firmware_sim)
endif()

ament_package()
