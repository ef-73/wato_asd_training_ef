cmake_minimum_required(VERSION 3.10)
project(map_memory)

# Use C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ==== Dependencies ====
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)  # if your node ever uses odom or poses

# ==== Library: map_memory_core ====
add_library(map_memory_lib
  src/map_memory_core.cpp
)

# Where to find headers (include/map_memory_core.hpp)
target_include_directories(map_memory_lib
  PUBLIC
    include
)

ament_target_dependencies(map_memory_lib
  rclcpp
  nav_msgs
  geometry_msgs
)

# ==== Executable: map_memory_node ====
add_executable(map_memory_node
  src/map_memory_node.cpp
)

# Node also needs the include dir (for map_memory_core.hpp)
target_include_directories(map_memory_node
  PUBLIC
    include
)

ament_target_dependencies(map_memory_node
  rclcpp
  nav_msgs
  geometry_msgs
)

# Link the node against the core library
target_link_libraries(map_memory_node
  map_memory_lib
)

# ==== Install ====
install(TARGETS
  map_memory_lib
  map_memory_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)

# ==== Export package ====
ament_export_dependencies(
  rclcpp
  nav_msgs
  geometry_msgs
)

ament_package()
