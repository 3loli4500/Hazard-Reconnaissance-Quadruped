cmake_minimum_required(VERSION 3.8)
project(hrq_operator)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Boost REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hrq_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)

# What the screen shows, and the web server: no ROS. Unit tested with gtest.
add_library(operator_core src/operator_state.cpp src/web_server.cpp)
target_include_directories(operator_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(operator_core
  PUBLIC Boost::headers Threads::Threads PRIVATE nlohmann_json::nlohmann_json)

add_library(operator_node_core src/operator_node.cpp)
target_link_libraries(operator_node_core PUBLIC operator_core opencv_core opencv_imgcodecs)
ament_target_dependencies(operator_node_core PUBLIC
  ament_index_cpp cv_bridge geometry_msgs hrq_interfaces nav_msgs rclcpp sensor_msgs)

add_executable(operator_node src/main.cpp)
target_link_libraries(operator_node operator_node_core)

install(TARGETS operator_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch web DESTINATION share/${PROJECT_NAME})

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
  ament_add_gtest(test_operator_state test/test_operator_state.cpp)
  target_link_libraries(test_operator_state operator_core nlohmann_json::nlohmann_json)

  ament_add_gtest(test_operator_node test/test_operator_node.cpp)
  target_link_libraries(test_operator_node operator_node_core nlohmann_json::nlohmann_json)
  target_compile_definitions(test_operator_node PRIVATE
    WEB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/web")
endif()

ament_package()
