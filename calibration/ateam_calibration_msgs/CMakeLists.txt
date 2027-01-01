cmake_minimum_required(VERSION 3.8)
project(ateam_calibration_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/CurrentLoopGains.msg
  msg/CurrentLoopModel.msg
  msg/LiveTrace.msg
  msg/StepMetrics.msg
  msg/SweepConfig.msg
  msg/SweepResult.msg
  msg/SweepStatus.msg
  msg/TuningPoint.msg
  srv/ListSweeps.srv
  srv/LoadSweep.srv
  srv/PreviewGains.srv
  srv/StartSweep.srv
  DEPENDENCIES builtin_interfaces
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
