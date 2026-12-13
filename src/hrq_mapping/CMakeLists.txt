cmake_minimum_required(VERSION 3.8)
project(hrq_mapping)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hrq_interfaces REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(vision_msgs REQUIRED)

# Pure logic: no ROS. Unit tested with gtest.
add_library(hazard_list src/hazard_list.cpp)
target_include_directories(hazard_list PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(hazard_list_node_core src/hazard_list_node.cpp)
target_link_libraries(hazard_list_node_core PUBLIC hazard_list)
ament_target_dependencies(hazard_list_node_core PUBLIC
  hrq_interfaces message_filters nav_msgs rclcpp sensor_msgs tf2 tf2_geometry_msgs tf2_ros
  vision_msgs)

add_executable(hazard_list_node src/main.cpp)
target_link_libraries(hazard_list_node hazard_list_node_core)

install(TARGETS hazard_list_node RUNTIME DESTINATION lib/${PROJECT_NAME})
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
  ament_add_gtest(test_hazard_list test/test_hazard_list.cpp)
  target_link_libraries(test_hazard_list hazard_list)

  ament_add_gtest(test_hazard_list_node test/test_hazard_list_node.cpp)
  target_link_libraries(test_hazard_list_node hazard_list_node_core)
endif()

ament_package()
