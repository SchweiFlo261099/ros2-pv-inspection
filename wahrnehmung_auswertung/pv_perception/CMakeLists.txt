# Keep vision algorithms in independent libraries so the tests can run without ROS nodes.
cmake_minimum_required(VERSION 3.8)
project(pv_perception)

# FIX: use Ubuntu's Eigen, not the private copy inside ros-jazzy-ortools-vendor
# (that copy adds a broken "EIGEN_MPL2_ONLY" flag to every compile command)
set(Eigen3_DIR "/usr/share/eigen3/cmake" CACHE PATH "Eigen3 config directory" FORCE)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(pv_interfaces REQUIRED)
find_package(image_geometry REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common sample_consensus segmentation filters)

# The detector as a small library (no ROS inside)
add_library(pv_module_detector STATIC src/module_detector.cpp)
target_include_directories(pv_module_detector PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(pv_module_detector PUBLIC ${OpenCV_LIBS})
target_compile_features(pv_module_detector PUBLIC cxx_std_17)

# The 3D localizer (no ROS inside)
add_library(pv_module_localizer STATIC src/module_localizer.cpp)
target_include_directories(pv_module_localizer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${PCL_INCLUDE_DIRS})
target_link_libraries(pv_module_localizer PUBLIC ${PCL_LIBRARIES} Eigen3::Eigen)
target_compile_definitions(pv_module_localizer PUBLIC ${PCL_DEFINITIONS})
target_compile_features(pv_module_localizer PUBLIC cxx_std_17)

# Merging sightings into stable modules (no ROS inside)
add_library(pv_module_tracker STATIC src/module_tracker.cpp)
target_link_libraries(pv_module_tracker PUBLIC pv_module_localizer)
target_compile_features(pv_module_tracker PUBLIC cxx_std_17)

# Thermal evaluation of the frozen map (no ROS inside)
add_library(pv_thermal_evaluator STATIC src/thermal_evaluator.cpp)
target_include_directories(pv_thermal_evaluator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(pv_thermal_evaluator PUBLIC ${OpenCV_LIBS} Eigen3::Eigen)
target_compile_features(pv_thermal_evaluator PUBLIC cxx_std_17)

# The node
add_executable(module_detector_node src/module_detector_node.cpp)
target_include_directories(module_detector_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(module_detector_node PUBLIC c_std_99 cxx_std_17)
target_link_libraries(module_detector_node
  pv_module_detector pv_module_localizer pv_module_tracker pv_thermal_evaluator)
ament_target_dependencies(
  module_detector_node
  "rclcpp"
  "std_msgs"
  "geometry_msgs"
  "sensor_msgs"
  "visualization_msgs"
  "nav_msgs"
  "diagnostic_msgs"
  "tf2"
  "tf2_ros"
  "cv_bridge"
  "pv_interfaces"
  "image_geometry"
  "tf2_eigen"
  "tf2_sensor_msgs"
  "pcl_conversions"
)

# The test tool
add_executable(detector_tool src/detector_tool.cpp)
target_link_libraries(detector_tool pv_module_detector)

install(TARGETS module_detector_node detector_tool
  DESTINATION lib/${PROJECT_NAME})

# Launch file (starts the node with use_sim_time:=true)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

# PDF report of an inspection (Python, uses the running pv_perception node)
install(PROGRAMS scripts/pv_report.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_module_detector test/test_module_detector.cpp)
  target_link_libraries(test_module_detector pv_module_detector)
  ament_add_gtest(test_module_localizer test/test_module_localizer.cpp)
  target_link_libraries(test_module_localizer pv_module_localizer)
  ament_add_gtest(test_module_tracker test/test_module_tracker.cpp)
  target_link_libraries(test_module_tracker pv_module_tracker)
  ament_add_gtest(test_thermal_evaluator test/test_thermal_evaluator.cpp)
  target_link_libraries(test_thermal_evaluator pv_thermal_evaluator)
  # skip the copyright and cpplint checks
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
