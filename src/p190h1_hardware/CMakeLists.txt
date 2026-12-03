cmake_minimum_required(VERSION 3.16)
project(p190h1_hardware LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(Eigen3 REQUIRED NO_MODULE)

# ROS に依存しない中核部（単体試験はこれだけで回る）
add_library(p190h1_core STATIC
  src/core/so3_poly_model.cpp
  src/core/models.cpp
  src/core/protocol.cpp
  src/core/driver.cpp
  src/core/mock.cpp
  src/core/linux_io.cpp
)
set_target_properties(p190h1_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(p190h1_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(p190h1_core PUBLIC Eigen3::Eigen)
# 1 ms 周期に収めるため最適化する。Jetson では -DP190H1_NATIVE=ON で -mcpu=native も付ける
option(P190H1_NATIVE "CPU 固有の最適化" OFF)
target_compile_options(p190h1_core PRIVATE -O3)
target_compile_definitions(p190h1_core PRIVATE NDEBUG)
if(P190H1_NATIVE)
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
    target_compile_options(p190h1_core PRIVATE -mcpu=native)
  else()
    target_compile_options(p190h1_core PRIVATE -march=native)
  endif()
endif()

find_package(ament_cmake QUIET)

if(ament_cmake_FOUND)
  # ---- ROS 2（Humble）の ros2_control プラグイン ----
  find_package(hardware_interface REQUIRED)
  find_package(pluginlib REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rclcpp_lifecycle REQUIRED)

  add_library(p190h1_hardware SHARED src/p190h1_system.cpp)
  target_include_directories(p190h1_hardware PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_link_libraries(p190h1_hardware p190h1_core)
  ament_target_dependencies(p190h1_hardware hardware_interface pluginlib rclcpp rclcpp_lifecycle)
  pluginlib_export_plugin_description_file(hardware_interface p190h1_hardware.xml)

  install(TARGETS p190h1_core p190h1_hardware
    EXPORT export_p190h1_hardware
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
  install(DIRECTORY include/ DESTINATION include)

  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_core test/test_core.cpp)
    target_link_libraries(test_core p190h1_core)
  endif()

  ament_export_include_directories(include)
  ament_export_libraries(p190h1_hardware)
  ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle Eigen3)
  ament_package()
else()
  # ---- ROS なしでの単体試験 ----
  message(STATUS "ament_cmake が無いので、中核部と単体試験だけをビルドする")
  enable_testing()
  find_package(GTest REQUIRED)
  add_executable(test_core test/test_core.cpp)
  target_link_libraries(test_core p190h1_core GTest::gtest_main)
  add_test(NAME test_core COMMAND test_core)
endif()
