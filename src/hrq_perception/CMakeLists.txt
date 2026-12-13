cmake_minimum_required(VERSION 3.12)
project(hrq_perception)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
# Inference and image code is too slow without optimisation.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(onnxruntime_vendor REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

# Pure logic: no ROS, no OpenCV. Unit tested with gtest.
add_library(detection_logic src/detection_logic.cpp)
target_include_directories(detection_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# Backend interface, registry and drawing: OpenCV images, no ROS.
add_library(detector_core src/detector_backend.cpp src/annotate.cpp)
target_link_libraries(detector_core PUBLIC detection_logic ${OpenCV_LIBS})
target_include_directories(detector_core PUBLIC ${OpenCV_INCLUDE_DIRS})

# Backends register themselves by name (SYS-MOD-06): to add one, add its source file here.
# An object library, so the linker keeps files that are only reached through the registry.
add_library(detector_backends OBJECT src/onnx_backend.cpp)
target_link_libraries(detector_backends PUBLIC detector_core onnxruntime::onnxruntime)

add_library(detector_node_core src/detector_node.cpp)
target_link_libraries(detector_node_core PUBLIC detector_core)
ament_target_dependencies(detector_node_core PUBLIC
  ament_index_cpp cv_bridge rclcpp sensor_msgs std_msgs vision_msgs)

add_executable(detector_node src/main.cpp)
target_link_libraries(detector_node detector_node_core detector_backends)

install(TARGETS detector_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/setup_gpu.sh DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch models DESTINATION share/${PROJECT_NAME})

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
  ament_add_gtest(test_detection_logic test/test_detection_logic.cpp)
  target_link_libraries(test_detection_logic detection_logic)

  ament_add_gtest(test_onnx_backend test/test_onnx_backend.cpp)
  target_link_libraries(test_onnx_backend detector_core detector_backends)
  target_compile_definitions(test_onnx_backend PRIVATE
    TEST_MODEL="${CMAKE_CURRENT_SOURCE_DIR}/test/data/tiny.onnx"
    SHIPPED_MODEL="${CMAKE_CURRENT_SOURCE_DIR}/models/hrq_hazards_v2.onnx")

  ament_add_gtest(test_detector_node test/test_detector_node.cpp)
  target_link_libraries(test_detector_node detector_node_core)
endif()

ament_package()
