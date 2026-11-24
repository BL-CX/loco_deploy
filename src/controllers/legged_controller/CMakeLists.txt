cmake_minimum_required(VERSION 3.16)
project(legged_controller)

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)
find_package(TBB REQUIRED COMPONENTS tbb)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(control_input_msgs REQUIRED)
find_package(robot_model REQUIRED)
find_package(policy_runtime REQUIRED)
find_package(legged_parameters REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(diagnostic_updater REQUIRED)
add_library(${PROJECT_NAME} SHARED
  src/controller.cpp src/fsm/fsm.cpp src/fsm/state.cpp
  src/fsm/state_passive.cpp src/fsm/state_getup.cpp
  src/fsm/state_getdown.cpp src/fsm/state_freestand.cpp
  src/fsm/state_rl.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} PUBLIC controller_interface pluginlib control_input_msgs robot_model sensor_msgs realtime_tools diagnostic_updater)
target_link_libraries(${PROJECT_NAME} PUBLIC policy_runtime::policy_runtime legged_parameters::legged_parameters Threads::Threads TBB::tbb)
pluginlib_export_plugin_description_file(controller_interface legged_controller.xml)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(controller_interface pluginlib robot_model policy_runtime sensor_msgs control_input_msgs legged_parameters Threads TBB realtime_tools diagnostic_updater)
ament_package()
