cmake_minimum_required(VERSION 3.5)
project(voxblox_ros)

set(CMAKE_CXX_STANDARD 14)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(voxblox REQUIRED)
find_package(gflags_vendor REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(voxblox_msgs REQUIRED)

add_library(${PROJECT_NAME}
  src/transformer.cc
  src/np_tsdf_server.cc
  src/voxfield_server.cc
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME} PUBLIC
  "rclcpp"
  "voxblox"
  "gflags_vendor"
  "cv_bridge"
  "tf2_ros"
  "pcl_conversions"
  "voxblox_msgs"
)

add_executable(np_tsdf_server
  src/np_tsdf_server_node.cc
)
ament_target_dependencies(np_tsdf_server ${PROJECT_NAME})
target_link_libraries(np_tsdf_server ${PROJECT_NAME})

add_executable(voxfield_server
  src/voxfield_server_node.cc
)
ament_target_dependencies(voxfield_server ${PROJECT_NAME})
target_link_libraries(voxfield_server ${PROJECT_NAME})

install(TARGETS
  ${PROJECT_NAME}
  np_tsdf_server
  voxfield_server
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(rclcpp voxblox)

ament_package()
