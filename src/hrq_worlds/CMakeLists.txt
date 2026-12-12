cmake_minimum_required(VERSION 3.8)
project(hrq_worlds)

find_package(ament_cmake REQUIRED)

# Data only: Gazebo models, worlds and the world catalogue (D-021).
install(DIRECTORY config launch models worlds
  DESTINATION share/${PROJECT_NAME})

# Gazebo finds model://<name> through GZ_SIM_RESOURCE_PATH; the hook adds this package's models
# when the workspace is sourced, so no file holds an absolute path.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # License deferred (D-009): no copyright headers yet.
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
