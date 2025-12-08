cmake_minimum_required(VERSION 3.5)
project(voxblox_ros)

set(CMAKE_CXX_STANDARD 14)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(voxblox REQUIRED)
find_package(gflags REQUIRED)
find_package(glog REQUIRED)
find_package(Protobuf REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(voxblox_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(minkindr_conversions REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rviz_common REQUIRED)

add_library(${PROJECT_NAME}
  src/transformer.cc
  src/np_tsdf_server.cc
  src/voxfield_server.cc
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${GFLAGS_INCLUDE_DIRS}
  ${PROTOBUF_INCLUDE_DIRS}
)

ament_target_dependencies(${PROJECT_NAME} PUBLIC
  "rclcpp"
  "voxblox"
  "cv_bridge"
  "tf2_ros"
  "tf2_eigen"
  "tf2_geometry_msgs"
  "pcl_conversions"
  "voxblox_msgs"
  "std_srvs"
  "minkindr_conversions"
  "visualization_msgs"
  "geometry_msgs"
  "rviz_common"
)

# Link voxblox libraries including the proto library
target_link_libraries(${PROJECT_NAME} PUBLIC 
  ${GFLAGS_LIBRARIES}
  protobuf::libprotobuf
  glog::glog
  tf2::tf2
  tf2_eigen::tf2_eigen
  tf2_geometry_msgs::tf2_geometry_msgs
)

if(TARGET voxblox::voxblox)
  target_link_libraries(${PROJECT_NAME} PUBLIC voxblox::voxblox)
endif()

if(TARGET voxblox::voxblox_proto)
  target_link_libraries(${PROJECT_NAME} PUBLIC voxblox::voxblox_proto)
else()
  find_library(VOXBLOX_PROTO_LIB NAMES voxblox_proto)
  if(VOXBLOX_PROTO_LIB)
    target_link_libraries(${PROJECT_NAME} PUBLIC ${VOXBLOX_PROTO_LIB})
  endif()
endif()

if(NOT TARGET voxblox::voxblox)
  find_library(VOXBLOX_LIB NAMES voxblox)
  if(VOXBLOX_LIB)
    target_link_libraries(${PROJECT_NAME} PUBLIC ${VOXBLOX_LIB})
  endif()
endif()

add_executable(np_tsdf_server
  src/np_tsdf_server_node.cc
)
target_link_libraries(np_tsdf_server ${PROJECT_NAME} glog::glog protobuf::libprotobuf)

add_executable(voxfield_server
  src/voxfield_server_node.cc
)
target_link_libraries(voxfield_server ${PROJECT_NAME} glog::glog protobuf::libprotobuf)

install(TARGETS
  ${PROJECT_NAME}
  np_tsdf_server
  voxfield_server
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  src/dummy_transform_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY launch cfg
  DESTINATION share/${PROJECT_NAME}
)


ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(rclcpp voxblox visualization_msgs geometry_msgs tf2_geometry_msgs)

ament_package()
