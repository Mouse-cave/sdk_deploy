cmake_minimum_required(VERSION 3.5)
project(drdds)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

if(DRDDS_ONBOARD_C)
  # Explicit native deployment build. Ordinary colcon workspaces still export
  # all the language bindings selected by the installed ROS distribution.
  find_package(ament_cmake_core REQUIRED)
  find_package(rosidl_cmake REQUIRED)
  find_package(rosidl_generator_type_description REQUIRED)
  find_package(rosidl_generator_c REQUIRED)
  find_package(rosidl_typesupport_fastrtps_c REQUIRED)
  find_package(rosidl_typesupport_introspection_c REQUIRED)
  find_package(rosidl_typesupport_c REQUIRED)
  set(_watch_interfaces CONFIGURE_DEPENDS)
else()
  find_package(ament_cmake REQUIRED)
  find_package(rosidl_default_generators REQUIRED)
endif()
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

file(GLOB_RECURSE MSG_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/msg" ${_watch_interfaces} "msg/*.msg")
list(TRANSFORM MSG_FILES PREPEND "msg/")

file(GLOB_RECURSE SRV_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/srv" ${_watch_interfaces} "srv/*.srv")
list(TRANSFORM SRV_FILES PREPEND "srv/")

if(DRDDS_ONBOARD_C)
  # Fast RTPS pulls in the C++ generator transitively. Dispatch only the C
  # generators in this directory, keeping all messages, services and hashes.
  list(FILTER AMENT_EXTENSIONS_rosidl_generate_idl_interfaces INCLUDE REGEX
    "^rosidl_(generator_(c|type_description)|typesupport(_fastrtps|_introspection)?_c):")
endif()
rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES geometry_msgs std_msgs sensor_msgs
)

if(DRDDS_ONBOARD_C)
  # Generated descriptor files repeat private file-scope identifiers.
  get_target_property(_c_files drdds__rosidl_generator_c SOURCES)
  foreach(_file IN LISTS _c_files)
    if(_file MATCHES "__description[.]c$")
      set_source_files_properties("${_file}" PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
    endif()
  endforeach()
  set_target_properties(
    drdds__rosidl_generator_c
    drdds__rosidl_typesupport_c
    drdds__rosidl_typesupport_fastrtps_c
    drdds__rosidl_typesupport_introspection_c
    PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)

  # One ROSIDL command emits the C headers and sources. Consumers can start
  # compiling as soon as the headers exist, before libdrdds has been linked.
  add_custom_target(drdds_c_headers DEPENDS
    "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_c/drdds/msg/joints_data.h")
  add_dependencies(drdds_c_headers drdds__rosidl_generator_type_description)
  add_dependencies(drdds__rosidl_generator_c drdds_c_headers)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()

