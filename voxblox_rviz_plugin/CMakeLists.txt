cmake_minimum_required(VERSION 3.5)
project(voxblox_rviz_plugin)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall)

find_package(ament_cmake REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(rviz_ogre_vendor REQUIRED)
find_package(rviz_default_plugins REQUIRED)
find_package(minkindr REQUIRED)
find_package(voxblox_msgs REQUIRED)
find_package(Qt5 COMPONENTS Core Widgets REQUIRED)
find_package(pluginlib REQUIRED)


set(CMAKE_AUTOMOC ON)


# Use Qt5 for ROS2
set(QT_LIBRARIES Qt5::Widgets)
set(INCLUDE_FILES_QT
  include/voxblox_rviz_plugin/voxblox_mesh_display.h
  include/voxblox_rviz_plugin/voxblox_multi_mesh_display.h
  include/voxblox_rviz_plugin/voxblox_mesh_visual.h
  include/voxblox_rviz_plugin/material_loader.h
)
qt5_wrap_cpp(MOC_FILES ${INCLUDE_FILES_QT})


add_compile_definitions(QT_NO_KEYWORDS)


set(HEADER_FILES
  include/voxblox_rviz_plugin/voxblox_mesh_display.h
  include/voxblox_rviz_plugin/voxblox_multi_mesh_display.h
  include/voxblox_rviz_plugin/voxblox_mesh_visual.h
  include/voxblox_rviz_plugin/material_loader.h
)

set(SRC_FILES
  src/voxblox_mesh_display.cc
  src/voxblox_multi_mesh_display.cc
  src/voxblox_mesh_visual.cc
  src/material_loader.cc
)


add_library(${PROJECT_NAME} SHARED
  ${SRC_FILES}
  ${HEADER_FILES}
  ${MOC_FILES}
)
ament_target_dependencies(${PROJECT_NAME}
  rviz_common
  rviz_rendering
  rviz_ogre_vendor
  rviz_default_plugins
  minkindr
  voxblox_msgs
  Qt5
  pluginlib
)

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../voxblox/include>
  $<INSTALL_INTERFACE:include>
)


##########
# EXPORT #
##########

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(FILES plugin_description.xml
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY icons/
  DESTINATION share/${PROJECT_NAME}/icons)

install(DIRECTORY include/
  DESTINATION include)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(rviz_common)

ament_package()
