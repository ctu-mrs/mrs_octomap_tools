cmake_minimum_required(VERSION 3.20.0)
project(mrs_octomap_tools)

# Set the correct standards
set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Compiler options
add_compile_options(-O3 -DOCTOMAP_NODEBUGOUT)
add_compile_options(-fPIC)

# Set the compile options to show code warnings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

if(ENABLE_COVERAGE)
  message(WARNING "Building for coverage, the performance might be limited")
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} --coverage -fprofile-arcs")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} --coverage -fprofile-arcs")
  add_definitions("-O1")
  add_definitions("-g")
endif()

# Find dependencies
set(DEPENDENCIES
  ament_cmake
  rclcpp
  rclcpp_components
  std_msgs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  octomap
  octomap_msgs
  pcl_conversions
  mrs_lib
)

set(LIBRARIES
  OctomapTools_OctomapRvizVisualizer
  OctomapTools_OctomapEditor
  OctomapTools_OctomapSaver
)

foreach(DEP IN LISTS DEPENDENCIES)
  find_package(${DEP} REQUIRED)
endforeach()

find_package(PCL REQUIRED COMPONENTS common)

set(TARGET_DEPENDENCIES
  rclcpp::rclcpp
  rclcpp_components::component
  ${std_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${OCTOMAP_LIBRARIES}
  ${octomap_msgs_TARGETS}
  ${PCL_LIBRARIES}
  ${pcl_conversions_TARGETS}
  ${pcl_conversions_LIBRARIES}
  mrs_lib::mrs_lib
)

set(TARGET_INCLUDE_DIRS
  ${OCTOMAP_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${pcl_conversions_INCLUDE_DIRS}
)

# OctomapRvizVisualizer
add_library(OctomapTools_OctomapRvizVisualizer SHARED
  src/octomap_rviz_visualizer.cpp
)

target_link_libraries(OctomapTools_OctomapRvizVisualizer
  ${TARGET_DEPENDENCIES}
)

# OctomapEditor
add_library(OctomapTools_OctomapEditor SHARED
  src/octomap_editor.cpp
)

target_link_libraries(OctomapTools_OctomapEditor
  ${TARGET_DEPENDENCIES}
)

# OctomapSaver
add_library(OctomapTools_OctomapSaver SHARED
  src/octomap_saver.cpp
)

target_link_libraries(OctomapTools_OctomapSaver
  ${TARGET_DEPENDENCIES}
)

foreach(library IN LISTS LIBRARIES)
  target_include_directories(${library}
    PUBLIC
      $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
      $<INSTALL_INTERFACE:include>
      ${TARGET_INCLUDE_DIRS}
  )
endforeach()

rclcpp_components_register_nodes(OctomapTools_OctomapRvizVisualizer "OcTreeVisualizer" "ColorOcTreeVisualizer")
rclcpp_components_register_nodes(OctomapTools_OctomapEditor "OcTreeEditor" "ColorOcTreeEditor")
rclcpp_components_register_nodes(OctomapTools_OctomapSaver "OcTreeSaver" "ColorOcTreeSaver")

# --------------------------------------------------------------
# |                           Install                          |
# --------------------------------------------------------------

ament_export_libraries(${LIBRARIES})
install(
  TARGETS ${LIBRARIES}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY tmux/
  USE_SOURCE_PERMISSIONS
  DESTINATION share/${PROJECT_NAME}/tmux
)

ament_export_include_directories(include)
ament_export_targets(
  export_${PROJECT_NAME} HAS_LIBRARY_TARGET
)
ament_export_dependencies(
  ${DEPENDENCIES}
)
ament_package()
