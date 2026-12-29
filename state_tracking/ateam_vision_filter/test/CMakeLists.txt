find_package(ament_cmake_gmock REQUIRED)
ament_add_gmock(${PROJECT_NAME}_tests
  tracker_tests.cpp
  camera_model_tests.cpp
)
target_link_libraries(${PROJECT_NAME}_tests ${PROJECT_NAME})
target_include_directories(${PROJECT_NAME}_tests PRIVATE ../src)
set_target_properties(${PROJECT_NAME}_tests PROPERTIES CXX_STANDARD 23)
