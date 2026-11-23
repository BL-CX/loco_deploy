cmake_minimum_required(VERSION 3.16)
project(policy_runtime VERSION 0.1.0 LANGUAGES CXX)

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(legged_parameters REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui)

set(ONNXRUNTIME_ROOT "" CACHE PATH "Optional external ONNX Runtime C++ SDK")
option(POLICY_RUNTIME_WITH_ONNX "Enable ONNX inference when its C++ SDK is available" ON)
if(POLICY_RUNTIME_WITH_ONNX)
  find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
    HINTS "${ONNXRUNTIME_ROOT}/include"
    PATH_SUFFIXES onnxruntime onnxruntime/core/session)
  find_library(ONNXRUNTIME_LIBRARY NAMES onnxruntime libonnxruntime.so.1
    HINTS "${ONNXRUNTIME_ROOT}/lib")
endif()

add_library(${PROJECT_NAME} SHARED
  src/policy_runtime.cpp src/inference_runtime.cpp src/observation_buffer.cpp)
add_library(policy_runtime::policy_runtime ALIAS ${PROJECT_NAME})
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} PUBLIC sensor_msgs)
target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} PUBLIC legged_parameters::policy_parameters
  PRIVATE Eigen3::Eigen cv_bridge::cv_bridge ${OpenCV_LIBRARIES})
if(POLICY_RUNTIME_WITH_ONNX AND ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIBRARY)
  target_compile_definitions(${PROJECT_NAME} PRIVATE USE_ONNX)
  target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE "${ONNXRUNTIME_INCLUDE_DIR}")
  target_link_libraries(${PROJECT_NAME} PRIVATE "${ONNXRUNTIME_LIBRARY}")
  set_property(TARGET ${PROJECT_NAME} PROPERTY INSTALL_RPATH_USE_LINK_PATH TRUE)
  message(STATUS "policy_runtime: ONNX backend enabled")
else()
  message(STATUS "policy_runtime: ONNX backend disabled or SDK not found")
endif()

option(POLICY_RUNTIME_WITH_TORCH "Enable TorchScript when LibTorch is available" ON)
if(POLICY_RUNTIME_WITH_TORCH)
  find_package(Torch QUIET)
endif()
if(POLICY_RUNTIME_WITH_TORCH AND Torch_FOUND)
  target_compile_definitions(${PROJECT_NAME} PRIVATE USE_TORCH)
  target_link_libraries(${PROJECT_NAME} PRIVATE ${TORCH_LIBRARIES})
  set_property(TARGET ${PROJECT_NAME} PROPERTY INSTALL_RPATH_USE_LINK_PATH TRUE)
  message(STATUS "policy_runtime: TorchScript backend enabled")
else()
  message(STATUS "policy_runtime: TorchScript backend disabled or SDK not found")
endif()

install(TARGETS ${PROJECT_NAME} EXPORT export_policy_runtime
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_policy_runtime HAS_LIBRARY_TARGET NAMESPACE policy_runtime::)

ament_export_dependencies(legged_parameters sensor_msgs)
ament_package()
