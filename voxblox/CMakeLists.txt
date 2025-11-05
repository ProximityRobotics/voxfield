cmake_minimum_required(VERSION 3.5)
project(voxblox)


set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(minkindr REQUIRED)
# find_package(eigen_checks REQUIRED)
find_package(glog REQUIRED)
find_package(gflags REQUIRED)
find_package(Threads REQUIRED)

# PROTOBUF
find_package(Protobuf REQUIRED)
set(PROTO_DEFNS proto/voxblox/Block.proto proto/voxblox/Layer.proto)
protobuf_generate_cpp(PROTO_SRCS PROTO_HDRS ${PROTO_DEFNS})

####################
# SET SOURCE FILES #
####################

set(${PROJECT_NAME}_SRCS
  src/alignment/icp.cc
  src/core/block.cc
  src/core/esdf_map.cc
  src/core/tsdf_map.cc
  src/integrator/esdf_integrator.cc
  src/integrator/esdf_occ_integrator.cc
  src/integrator/integrator_utils.cc
  src/integrator/intensity_integrator.cc
  src/integrator/tsdf_integrator.cc
  src/integrator/np_tsdf_integrator.cc
  src/integrator/esdf_voxfield_integrator.cc
  src/integrator/esdf_occ_fiesta_integrator.cc
  src/integrator/esdf_occ_edt_integrator.cc
  src/io/mesh_ply.cc
  src/io/sdf_ply.cc
  src/mesh/marching_cubes.cc
  src/simulation/objects.cc
  src/simulation/simulation_world.cc
  src/utils/camera_model.cc
  src/utils/evaluation_utils.cc
  src/utils/layer_utils.cc
  src/utils/neighbor_tools.cc
  src/utils/protobuf_utils.cc
  src/utils/timing.cc
  src/utils/voxel_utils.cc
  src/utils/neighbor_tools_ex.cc
)

add_library(${PROJECT_NAME}_proto STATIC ${PROTO_SRCS})
target_link_libraries(${PROJECT_NAME}_proto PUBLIC ${Protobuf_LIBRARIES})
add_library(${PROJECT_NAME} SHARED ${${PROJECT_NAME}_SRCS})
target_link_libraries(${PROJECT_NAME}
  PUBLIC
    # eigen_checks
    ${PROJECT_NAME}_proto
    glog
    gflags
    ${Protobuf_LIBRARIES}
)

target_include_directories(${PROJECT_NAME}_proto PUBLIC ${Protobuf_INCLUDE_DIRS})
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(tsdf_to_esdf test/tsdf_to_esdf.cc)
target_link_libraries(tsdf_to_esdf ${PROJECT_NAME})

add_executable(test_load_esdf test/test_load_esdf.cc)
target_link_libraries(test_load_esdf ${PROJECT_NAME})

# Tests
add_custom_target(test_data)
add_custom_command(TARGET test_data
  COMMAND rm -rf test_data
  COMMAND mkdir -p test_data
  COMMAND cp -r ${CMAKE_SOURCE_DIR}/test/test_data/* test_data/ || :)

find_package(ament_cmake_gtest REQUIRED)
ament_add_gtest(test_approx_hash_array test/test_approx_hash_array.cc)
target_link_libraries(test_approx_hash_array ${PROJECT_NAME})

ament_add_gtest(test_tsdf_map test/test_tsdf_map.cc)
target_link_libraries(test_tsdf_map ${PROJECT_NAME})

ament_add_gtest(test_protobuf test/test_protobuf.cc)
target_link_libraries(test_protobuf ${PROJECT_NAME})

ament_add_gtest(test_tsdf_interpolator test/test_tsdf_interpolator.cc)
target_link_libraries(test_tsdf_interpolator ${PROJECT_NAME})

ament_add_gtest(test_layer test/test_layer.cc)
target_link_libraries(test_layer ${PROJECT_NAME})

ament_add_gtest(test_merge_integration test/test_merge_integration.cc)
target_link_libraries(test_merge_integration ${PROJECT_NAME})

ament_add_gtest(test_layer_utils test/test_layer_utils.cc)
target_link_libraries(test_layer_utils ${PROJECT_NAME})

ament_add_gtest(test_sdf_integrators test/test_sdf_integrators.cc)
target_link_libraries(test_sdf_integrators ${PROJECT_NAME})

ament_add_gtest(test_bucket_queue test/test_bucket_queue.cc)
target_link_libraries(test_bucket_queue ${PROJECT_NAME})

ament_add_gtest(test_clear_spheres test/test_clear_spheres.cc)
target_link_libraries(test_clear_spheres ${PROJECT_NAME})

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME} PUBLIC minkindr::minkindr)

# propagate glog/gflags/protobuf to downstream
ament_export_libraries(${PROJECT_NAME})
ament_export_include_directories(include)
ament_export_dependencies(glog gflags Protobuf)


# Install targets
install(TARGETS
  ${PROJECT_NAME}
  ${PROJECT_NAME}_proto
  tsdf_to_esdf
  test_load_esdf
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/ DESTINATION include)

ament_package()
