# Generate the shared wire types before building the nodes that consume them.
cmake_minimum_required(VERSION 3.8)
project(pv_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(unique_identifier_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MissionContext.msg"
  "msg/Module.msg"
  "msg/ModuleMap.msg"
  "msg/ModuleMeasurement.msg"
  "msg/ThermalReport.msg"
  "srv/FreezeModuleMap.srv"
  "action/InspectHouse.action"
  DEPENDENCIES
    action_msgs
    builtin_interfaces
    geometry_msgs
    sensor_msgs
    std_msgs
    unique_identifier_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
