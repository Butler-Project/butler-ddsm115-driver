cmake_minimum_required(VERSION 3.8)
project(ddsm115_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# We need C++17 or 23 as requested by user. C++23 was requested.
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ControlMode.msg"
  "msg/WheelVel.msg"
  "msg/WheelPos.msg"
  "msg/RawOdom.msg"
)

include_directories(include)

# Library for DDSM115 Protocol
add_library(ddsm115_lib
  src/ddsm115.cpp
)
target_include_directories(ddsm115_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

set(NODE_DEPS rclcpp rclcpp_components std_msgs sensor_msgs)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

# Component library
add_library(ddsm115_node_component SHARED src/ddsm115_node.cpp)
target_compile_definitions(ddsm115_node_component PRIVATE COMPONENT_ONLY)
ament_target_dependencies(ddsm115_node_component ${NODE_DEPS})
target_link_libraries(ddsm115_node_component ddsm115_lib ${cpp_typesupport_target})
rclcpp_components_register_nodes(ddsm115_node_component "DDSM115Node")

# Standalone executable
add_executable(ddsm115_driver_node src/ddsm115_node.cpp)
ament_target_dependencies(ddsm115_driver_node ${NODE_DEPS})
target_link_libraries(ddsm115_driver_node ddsm115_lib ${cpp_typesupport_target})

install(TARGETS
  ddsm115_lib
  ddsm115_node_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS ddsm115_driver_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/cmd_test.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
