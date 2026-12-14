cmake_minimum_required(VERSION 3.8)
project(hrq_teleop)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# ROS-free decision logic, unit tested with gtest.
add_library(estop_latch src/estop_latch.cpp)
target_include_directories(estop_latch PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(estop_node src/estop_node.cpp)
target_link_libraries(estop_node estop_latch)
ament_target_dependencies(estop_node rclcpp sensor_msgs std_msgs)

install(TARGETS estop_latch estop_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # License deferred (D-009): no copyright headers yet, so the copyright check and
  # cpplint's legal/copyright rule are off. Everything else in ament_lint_common runs.
  set(ament_cmake_copyright_FOUND TRUE)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_cpplint ament_cmake_pep257)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_cpplint REQUIRED)
  ament_cpplint(FILTERS "-legal/copyright")
  # Docstrings follow the Google style guide (D-050).
  find_package(ament_cmake_pep257 REQUIRED)
  ament_pep257("launch" "--convention" "google")

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_estop_latch test/test_estop_latch.cpp)
  target_link_libraries(test_estop_latch estop_latch)
endif()

ament_package()
