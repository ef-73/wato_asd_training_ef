cmake_minimum_required(VERSION 3.10)
project(planner)

# Use C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# ===== Library: planner_core =====
add_library(planner_core
  src/planner_core.cpp
)

# Tell compiler where to find planner_core.hpp
target_include_directories(planner_core
  PUBLIC
    include
)

ament_target_dependencies(planner_core
  rclcpp
  nav_msgs
  geometry_msgs
)

# ===== Executable: planner_node =====
add_executable(planner_node
  src/planner_node.cpp
)

# planner_node also needs to see headers
target_include_directories(planner_node
  PUBLIC
    include
)

ament_target_dependencies(planner_node
  rclcpp
  nav_msgs
  geometry_msgs
)

target_link_libraries(planner_node
  planner_core
)

# Install targets
install(TARGETS
  planner_core
  planner_node
  DESTINATION lib/${PROJECT_NAME}
)

# (Optional but nice) install headers
install(DIRECTORY include/
  DESTINATION include
)

ament_package()
