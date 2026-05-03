cmake_minimum_required(VERSION 3.8)
project(gem_cutter_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

# Include directories
include_directories(include)

# Serial communication library
add_library(gem_cutter_serial SHARED
  src/serial_interface.cpp
)
ament_target_dependencies(gem_cutter_serial
  rclcpp
  std_msgs
)

# Hardware interface plugin
add_library(gem_cutter_hardware SHARED
  src/gem_cutter_hardware.cpp
)
ament_target_dependencies(gem_cutter_hardware
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  pluginlib
  sensor_msgs
)
if(TARGET yaml-cpp::yaml-cpp)
# Link yaml-cpp - try different target names depending on version
if(TARGET yaml-cpp::yaml-cpp)
  target_link_libraries(gem_cutter_hardware gem_cutter_serial yaml-cpp::yaml-cpp)
elseif(TARGET yaml-cpp)
  target_link_libraries(gem_cutter_hardware gem_cutter_serial yaml-cpp)
else()
  # Direct library link as fallback
  target_link_libraries(gem_cutter_hardware gem_cutter_serial ${YAML_CPP_LIBRARIES})
endif()
elseif(TARGET yaml-cpp)
  target_link_libraries(gem_cutter_hardware 
    gem_cutter_serial
    yaml-cpp
  )
elseif(YAML_CPP_LIBRARY)
  target_link_libraries(gem_cutter_hardware 
    gem_cutter_serial
    ${YAML_CPP_LIBRARY}
  )
else()
  # Try to find and link yaml-cpp manually
  find_library(YAML_CPP_LIB yaml-cpp PATHS /usr/lib /usr/local/lib)
  if(YAML_CPP_LIB)
    target_link_libraries(gem_cutter_hardware 
      gem_cutter_serial
      ${YAML_CPP_LIB}
    )
  else()
    message(FATAL_ERROR "Could not find yaml-cpp library")
  endif()
endif()

# Export plugin
pluginlib_export_plugin_description_file(hardware_interface
  hardware_interface_plugin_description.xml)

install(TARGETS gem_cutter_serial gem_cutter_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(FILES hardware_interface_plugin_description.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

