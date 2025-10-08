cmake_minimum_required(VERSION 3.8)
project(perception_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# -----------------------------------------------------------------------------
# Dependencies
# -----------------------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS filters)

# -----------------------------------------------------------------------------
# Build Executables
# -----------------------------------------------------------------------------
add_executable(ground_filter src/ground_filter.cpp)
add_executable(pmf_ground_filter src/pmf_ground_filter.cpp)

ament_target_dependencies(ground_filter
  rclcpp
  sensor_msgs
  pcl_conversions
)

ament_target_dependencies(pmf_ground_filter
  rclcpp
  sensor_msgs
  pcl_conversions
)

target_include_directories(ground_filter PUBLIC
  $<BUILD_INTERFACE:${PCL_INCLUDE_DIRS}>
)

target_include_directories(pmf_ground_filter PUBLIC
  $<BUILD_INTERFACE:${PCL_INCLUDE_DIRS}>
)

target_link_libraries(ground_filter ${PCL_LIBRARIES})
target_link_libraries(pmf_ground_filter ${PCL_LIBRARIES})

# -----------------------------------------------------------------------------
# Install Executables
# -----------------------------------------------------------------------------
install(TARGETS
  ground_filter
  pmf_ground_filter
  DESTINATION lib/${PROJECT_NAME}
)

# -----------------------------------------------------------------------------
# Tests
# -----------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# -----------------------------------------------------------------------------
# Package Finalization
# -----------------------------------------------------------------------------
ament_package()
