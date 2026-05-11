cmake_minimum_required(VERSION 3.8)
project(mppi_moveit_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)

# Find Eigen3
find_package(Eigen3 REQUIRED)

# Add MPPI controller executable
add_executable(mppi_controller src/mppi_controller.cpp)

target_include_directories(mppi_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${EIGEN3_INCLUDE_DIRS}
)

target_compile_features(mppi_controller PUBLIC c_std_99 cxx_std_17)
target_link_libraries(mppi_controller ${Eigen3_LIBRARIES})

# Install minimal files
install(DIRECTORY
  launch
  urdf
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
