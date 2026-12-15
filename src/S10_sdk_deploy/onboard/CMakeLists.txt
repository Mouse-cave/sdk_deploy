cmake_minimum_required(VERSION 3.22)
project(s10_onboard)
if(NOT BUILD_PLATFORM STREQUAL "arm" OR NOT CORE)
  message(FATAL_ERROR "Build via the onboard Makefile on ARM64")
endif()

get_filename_component(SDK "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
set(THIRD_PARTY "${SDK}/third_party")

# Keep drdds' original build type and the SDK's original release flags.
set(DRDDS_ONBOARD_C ON)
add_subdirectory("${SDK}/../drdds" drdds)
find_package(rcl REQUIRED)
find_package(std_msgs REQUIRED)
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-w -fPIC)
include_directories(
  ${SDK}/include/types ${SDK}/include/utils
  ${SDK}/interface/robot ${SDK}/interface/user_command ${SDK}/interface/network
  ${SDK}/state_machine ${SDK}/run_policy
  ${THIRD_PARTY}/eigen ${THIRD_PARTY}/gamepad/include
  ${THIRD_PARTY}/onnxruntime/arm/include)

add_subdirectory("${SDK}/interface" interface)
# Release the gamepad build after C headers unblock the transport objects.
add_dependencies(interface drdds_c_headers)
set_target_properties(interface PROPERTIES UNITY_BUILD ON)

set(ros_deps rcl::rcl std_msgs::std_msgs__rosidl_typesupport_c)
add_library(transport_core OBJECT
  ${SDK}/interface/robot/ros_runtime.cpp
  ${SDK}/interface/robot/onboard_rcl.cpp)
target_compile_definitions(transport_core PRIVATE S10_ONBOARD_RCL)
add_dependencies(transport_core drdds_c_headers)
target_include_directories(transport_core PRIVATE
  ${CMAKE_CURRENT_BINARY_DIR}/drdds/rosidl_generator_c)
target_link_libraries(transport_core PRIVATE ${ros_deps})

# ROS discovers Fast RTPS and introspection by name at runtime.
add_custom_target(transport DEPENDS
  transport_core interface drdds__rosidl_typesupport_c
  drdds__rosidl_typesupport_fastrtps_c drdds__rosidl_typesupport_introspection_c)

set(core_objects ${CORE}/input.o ${CORE}/state.o ${CORE}/policy.o ${CORE}/gains.o)
set_source_files_properties(${core_objects} PROPERTIES EXTERNAL_OBJECT TRUE GENERATED TRUE)
add_executable(rl_deploy ${core_objects} $<TARGET_OBJECTS:transport_core>)
target_link_libraries(rl_deploy
  interface ${THIRD_PARTY}/onnxruntime/arm/lib/libonnxruntime.so
  ${ros_deps} drdds__rosidl_generator_c drdds__rosidl_typesupport_c
  -lpthread -lm -lrt -ldl -lstdc++)
target_link_options(rl_deploy PRIVATE -Wl,--disable-new-dtags)
set_target_properties(rl_deploy PROPERTIES
  BUILD_WITH_INSTALL_RPATH TRUE
  INSTALL_RPATH "${THIRD_PARTY}/onnxruntime/arm/lib;\$ORIGIN/.."
  INSTALL_RPATH_USE_LINK_PATH TRUE)

# The parent Makefile installs this executable by content. CMake's timestamp
# check can skip a same-size relink within one second on a fast host.
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/s10_sdk_deploy" "")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/COLCON_IGNORE" "")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/s10_sdk_deploy"
        DESTINATION share/ament_index/resource_index/packages)
install(FILES "${SDK}/package.xml" DESTINATION share/s10_sdk_deploy)
install(FILES setup.bash "${CMAKE_CURRENT_BINARY_DIR}/COLCON_IGNORE" DESTINATION .)

# Opt-in loopback probe, excluded from both the timed build and installation.
add_executable(s10_loopback EXCLUDE_FROM_ALL checks/loopback.cpp $<TARGET_OBJECTS:transport_core>)
target_compile_definitions(s10_loopback PRIVATE S10_ONBOARD_RCL)
target_link_libraries(s10_loopback PRIVATE ${ros_deps} drdds__rosidl_generator_c drdds__rosidl_typesupport_c)
set_target_properties(s10_loopback PROPERTIES BUILD_WITH_INSTALL_RPATH TRUE
  INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib" INSTALL_RPATH_USE_LINK_PATH TRUE)
