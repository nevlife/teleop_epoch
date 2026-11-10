cmake_minimum_required(VERSION 3.16)
project(teleop_epoch)

# colcon passes no build type.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(flux_wrapper REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tierlink REQUIRED)
pkg_check_modules(GST REQUIRED IMPORTED_TARGET gstreamer-1.0 gstreamer-app-1.0 gstreamer-video-1.0)

add_library(teleop_epoch_core STATIC
  src/control_logic.cpp src/guard.cpp src/h265_encoder.cpp src/messages.cpp)
set_target_properties(teleop_epoch_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(teleop_epoch_core PUBLIC cxx_std_17)
target_compile_options(teleop_epoch_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(teleop_epoch_core PUBLIC src)
target_link_libraries(teleop_epoch_core PUBLIC PkgConfig::GST)

add_library(teleop_video_component SHARED src/teleop_video.cpp)
target_compile_options(teleop_video_component PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(teleop_video_component
  teleop_epoch_core flux_wrapper::flux_wrapper tierlink::tierlink)
ament_target_dependencies(teleop_video_component rclcpp rclcpp_components sensor_msgs)
rclcpp_components_register_node(teleop_video_component
  PLUGIN "teleop_epoch::TeleopVideo" EXECUTABLE teleop_video_node)

add_library(teleop_control_component SHARED src/teleop_control.cpp)
target_compile_options(teleop_control_component PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(teleop_control_component teleop_epoch_core tierlink::tierlink)
ament_target_dependencies(teleop_control_component rclcpp rclcpp_components geometry_msgs std_msgs)
rclcpp_components_register_node(teleop_control_component
  PLUGIN "teleop_epoch::TeleopControl" EXECUTABLE teleop_control_node)

# A debugging operator: arms the vehicle and drives at a fixed speed, without video.
add_executable(teleop_operator src/teleop_operator_main.cpp)
target_link_libraries(teleop_operator teleop_epoch_core tierlink::tierlink)

install(TARGETS teleop_operator DESTINATION lib/${PROJECT_NAME})
install(TARGETS teleop_video_component teleop_control_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(name guard frame_gate h265_encoder control_logic)
    ament_add_gtest(test_${name} test/test_${name}.cpp TIMEOUT 120)
    target_link_libraries(test_${name} teleop_epoch_core)
  endforeach()
endif()

ament_package()
