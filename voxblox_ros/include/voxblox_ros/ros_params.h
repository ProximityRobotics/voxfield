#ifndef VOXBLOX_ROS_ROS_PARAMS_H_
#define VOXBLOX_ROS_ROS_PARAMS_H_

#include <rclcpp/rclcpp.hpp>

#include <voxblox/alignment/icp.h>
#include <voxblox/core/esdf_map.h>
#include <voxblox/core/occupancy_map.h>
#include <voxblox/core/tsdf_map.h>
#include <voxblox/integrator/esdf_integrator.h>
#include <voxblox/integrator/esdf_occ_edt_integrator.h>
#include <voxblox/integrator/esdf_occ_fiesta_integrator.h>
#include <voxblox/integrator/esdf_voxfield_integrator.h>
#include <voxblox/integrator/np_tsdf_integrator.h>
#include <voxblox/integrator/occupancy_integrator.h>
#include <voxblox/integrator/occupancy_tsdf_integrator.h>
#include <voxblox/integrator/tsdf_integrator.h>
#include <voxblox/mesh/mesh_integrator.h>

namespace voxblox {

inline TsdfMap::Config getTsdfMapConfigFromRosParam(
    const rclcpp::Node::SharedPtr& node) {
  TsdfMap::Config tsdf_config;

  /**
   * Workaround for OS X on mac mini not having specializations for float
   * for some reason.
   */
  double voxel_size = tsdf_config.tsdf_voxel_size;
  int voxels_per_side = tsdf_config.tsdf_voxels_per_side;
//   node->declare_parameter("tsdf_voxel_size", voxel_size);
  node->get_parameter("tsdf_voxel_size", voxel_size);
//   node->declare_parameter("tsdf_voxels_per_side", voxels_per_side);
  node->get_parameter("tsdf_voxels_per_side", voxels_per_side);
  if (!isPowerOfTwo(voxels_per_side)) {
    RCLCPP_ERROR(
        node->get_logger(),
        "voxels_per_side must be a power of 2, setting to default value");
    voxels_per_side = tsdf_config.tsdf_voxels_per_side;
  }

  tsdf_config.tsdf_voxel_size = static_cast<FloatingPoint>(voxel_size);
  tsdf_config.tsdf_voxels_per_side = voxels_per_side;

  return tsdf_config;
}

inline ICP::Config getICPConfigFromRosParam(
    const rclcpp::Node::SharedPtr& node) {
  ICP::Config icp_config;

  node->declare_parameter(
      "icp_min_match_ratio", icp_config.min_match_ratio);
  node->get_parameter("icp_min_match_ratio", icp_config.min_match_ratio);
  node->declare_parameter(
      "icp_subsample_keep_ratio", icp_config.subsample_keep_ratio);
  node->get_parameter(
      "icp_subsample_keep_ratio", icp_config.subsample_keep_ratio);
  node->declare_parameter("icp_mini_batch_size", icp_config.mini_batch_size);
  node->get_parameter("icp_mini_batch_size", icp_config.mini_batch_size);
  node->declare_parameter(
      "icp_refine_roll_pitch", icp_config.refine_roll_pitch);
  node->get_parameter("icp_refine_roll_pitch", icp_config.refine_roll_pitch);
  node->declare_parameter(
      "icp_inital_translation_weighting",
      icp_config.inital_translation_weighting);
  node->get_parameter(
      "icp_inital_translation_weighting",
      icp_config.inital_translation_weighting);
  node->declare_parameter(
      "icp_inital_rotation_weighting", icp_config.inital_rotation_weighting);
  node->get_parameter(
      "icp_inital_rotation_weighting", icp_config.inital_rotation_weighting);

  return icp_config;
}

inline TsdfIntegratorBase::Config getTsdfIntegratorConfigFromRosParam(
    const rclcpp::Node::SharedPtr& node) {
  TsdfIntegratorBase::Config integrator_config;

  integrator_config.voxel_carving_enabled = true;

  const TsdfMap::Config tsdf_config = getTsdfMapConfigFromRosParam(node);

  double max_weight = integrator_config.max_weight;
  // if negative, it means the multiplier of the voxel size
  float truncation_distance = -2.0;

  node->declare_parameter("truncation_distance", truncation_distance);
  node->get_parameter("truncation_distance", truncation_distance);

  integrator_config.default_truncation_distance =
      truncation_distance > 0
          ? truncation_distance
          : -truncation_distance * tsdf_config.tsdf_voxel_size;

  node->declare_parameter(
      "voxel_carving_enabled", integrator_config.voxel_carving_enabled);
  node->get_parameter(
      "voxel_carving_enabled", integrator_config.voxel_carving_enabled);

  node->declare_parameter(
      "max_ray_length_m", integrator_config.max_ray_length_m);
  node->get_parameter(
      "max_ray_length_m", integrator_config.max_ray_length_m);
  node->declare_parameter(
      "min_ray_length_m", integrator_config.min_ray_length_m);
  node->get_parameter(
      "min_ray_length_m", integrator_config.min_ray_length_m);
  node->declare_parameter("max_weight", max_weight);
  node->get_parameter("max_weight", max_weight);
  integrator_config.max_weight = static_cast<float>(max_weight);
  node->declare_parameter(
      "use_const_weight", integrator_config.use_const_weight);
  node->get_parameter(
      "use_const_weight", integrator_config.use_const_weight);
  node->declare_parameter(
      "use_weight_dropoff", integrator_config.use_weight_dropoff);
  node->get_parameter(
      "use_weight_dropoff", integrator_config.use_weight_dropoff);
  node->declare_parameter("allow_clear", integrator_config.allow_clear);
  node->get_parameter("allow_clear", integrator_config.allow_clear);
  node->declare_parameter(
      "start_voxel_subsampling_factor",
      integrator_config.start_voxel_subsampling_factor);
  node->get_parameter(
      "start_voxel_subsampling_factor",
      integrator_config.start_voxel_subsampling_factor);
  node->declare_parameter(
      "max_consecutive_ray_collisions",
      integrator_config.max_consecutive_ray_collisions);
  node->get_parameter(
      "max_consecutive_ray_collisions",
      integrator_config.max_consecutive_ray_collisions);
  node->declare_parameter(
      "clear_checks_every_n_frames",
      integrator_config.clear_checks_every_n_frames);
  node->get_parameter(
      "clear_checks_every_n_frames",
      integrator_config.clear_checks_every_n_frames);
  node->declare_parameter(
      "max_integration_time_s", integrator_config.max_integration_time_s);
  node->get_parameter(
      "max_integration_time_s", integrator_config.max_integration_time_s);
  node->declare_parameter(
      "anti_grazing", integrator_config.enable_anti_grazing);
  node->get_parameter(
      "anti_grazing", integrator_config.enable_anti_grazing);
  node->declare_parameter(
      "use_sparsity_compensation_factor",
      integrator_config.use_sparsity_compensation_factor);
  node->get_parameter(
      "use_sparsity_compensation_factor",
      integrator_config.use_sparsity_compensation_factor);
  node->declare_parameter(
      "sparsity_compensation_factor",
      integrator_config.sparsity_compensation_factor);
  node->get_parameter(
      "sparsity_compensation_factor",
      integrator_config.sparsity_compensation_factor);
  node->declare_parameter(
      "integration_order_mode", integrator_config.integration_order_mode);
  node->get_parameter(
      "integration_order_mode", integrator_config.integration_order_mode);
  float integrator_threads = std::thread::hardware_concurrency();
  node->declare_parameter("integrator_threads", integrator_threads);
  node->get_parameter("integrator_threads", integrator_threads);
  integrator_config.integrator_threads = static_cast<int>(integrator_threads);
  node->declare_parameter(
      "merge_with_clear", integrator_config.merge_with_clear);
  node->get_parameter(
      "merge_with_clear", integrator_config.merge_with_clear);

  return integrator_config;
}

inline NpTsdfIntegratorBase::Config getNpTsdfIntegratorConfigFromRosParam(
    const rclcpp::Node::SharedPtr& node) {
  NpTsdfIntegratorBase::Config integrator_config;

  integrator_config.voxel_carving_enabled = true;

  const TsdfMap::Config tsdf_config = getTsdfMapConfigFromRosParam(node);

  double max_weight = integrator_config.max_weight;
  // if negative, it means the multiplier of the voxel size
  float truncation_distance = -2.0;

  node->declare_parameter("truncation_distance", truncation_distance);
  node->get_parameter("truncation_distance", truncation_distance);

  integrator_config.default_truncation_distance =
      truncation_distance > 0
          ? truncation_distance
          : -truncation_distance * tsdf_config.tsdf_voxel_size;

  node->declare_parameter(
      "voxel_carving_enabled", integrator_config.voxel_carving_enabled);
  node->get_parameter(
      "voxel_carving_enabled", integrator_config.voxel_carving_enabled);

  node->declare_parameter(
      "max_ray_length_m", integrator_config.max_ray_length_m);
  node->get_parameter(
      "max_ray_length_m", integrator_config.max_ray_length_m);
  node->declare_parameter(
      "min_ray_length_m", integrator_config.min_ray_length_m);
  node->get_parameter(
      "min_ray_length_m", integrator_config.min_ray_length_m);
  node->declare_parameter("max_weight", max_weight);
  node->get_parameter("max_weight", max_weight);
  integrator_config.max_weight = static_cast<float>(max_weight);
  node->declare_parameter(
      "use_const_weight", integrator_config.use_const_weight);
  node->get_parameter(
      "use_const_weight", integrator_config.use_const_weight);
  node->declare_parameter(
      "weight_reduction_exp",
      integrator_config.weight_reduction_exp);  // NOLINT
  node->get_parameter(
      "weight_reduction_exp",
      integrator_config.weight_reduction_exp);
  node->declare_parameter(
      "use_weight_dropoff", integrator_config.use_weight_dropoff);
  node->get_parameter(
      "use_weight_dropoff", integrator_config.use_weight_dropoff);
  node->declare_parameter(
      "weight_dropoff_epsilon",
      integrator_config.weight_dropoff_epsilon);  // NOLINT
  node->get_parameter(
      "weight_dropoff_epsilon",
      integrator_config.weight_dropoff_epsilon);
  node->declare_parameter("allow_clear", integrator_config.allow_clear);
  node->get_parameter("allow_clear", integrator_config.allow_clear);
  node->declare_parameter(
      "start_voxel_subsampling_factor",
      integrator_config.start_voxel_subsampling_factor);
  node->get_parameter(
      "start_voxel_subsampling_factor",
      integrator_config.start_voxel_subsampling_factor);
  node->declare_parameter(
      "max_consecutive_ray_collisions",
      integrator_config.max_consecutive_ray_collisions);
  node->get_parameter(
      "max_consecutive_ray_collisions",
      integrator_config.max_consecutive_ray_collisions);
  node->declare_parameter(
      "clear_checks_every_n_frames",
      integrator_config.clear_checks_every_n_frames);
  node->get_parameter(
      "clear_checks_every_n_frames",
      integrator_config.clear_checks_every_n_frames);
  node->declare_parameter(
      "max_integration_time_s", integrator_config.max_integration_time_s);
  node->get_parameter(
      "max_integration_time_s", integrator_config.max_integration_time_s);
  node->declare_parameter(
      "anti_grazing", integrator_config.enable_anti_grazing);
  node->get_parameter(
      "anti_grazing", integrator_config.enable_anti_grazing);
  node->declare_parameter(
      "use_sparsity_compensation_factor",
      integrator_config.use_sparsity_compensation_factor);
  node->get_parameter(
      "use_sparsity_compensation_factor",
      integrator_config.use_sparsity_compensation_factor);
  node->declare_parameter(
      "sparsity_compensation_factor",
      integrator_config.sparsity_compensation_factor);
  node->get_parameter(
      "sparsity_compensation_factor",
      integrator_config.sparsity_compensation_factor);
  node->declare_parameter(
      "integration_order_mode", integrator_config.integration_order_mode);
  node->get_parameter(
      "integration_order_mode", integrator_config.integration_order_mode);
  float integrator_threads = std::thread::hardware_concurrency();
  node->declare_parameter("integrator_threads", integrator_threads);
  node->get_parameter("integrator_threads", integrator_threads);
  integrator_config.integrator_threads = static_cast<int>(integrator_threads);
  node->declare_parameter(
      "merge_with_clear", integrator_config.merge_with_clear);
  node->get_parameter(
      "merge_with_clear", integrator_config.merge_with_clear);
  node->declare_parameter(
      "normal_available", integrator_config.normal_available);
  node->get_parameter(
      "normal_available", integrator_config.normal_available);
  node->declare_parameter(
      "reliable_band_ratio", integrator_config.reliable_band_ratio);
  node->get_parameter(
      "reliable_band_ratio", integrator_config.reliable_band_ratio);
  node->declare_parameter(
      "curve_assumption", integrator_config.curve_assumption);
  node->get_parameter(
      "curve_assumption", integrator_config.curve_assumption);
  node->declare_parameter(
      "reliable_normal_ratio_thre",
      integrator_config.reliable_normal_ratio_thre);
  node->get_parameter(
      "reliable_normal_ratio_thre",
      integrator_config.reliable_normal_ratio_thre);

  return integrator_config;
}

inline EsdfMap::Config getEsdfMapConfigFromRosParam(
    const rclcpp::Node::SharedPtr& node) {
  EsdfMap::Config esdf_config;

  const TsdfMap::Config tsdf_config = getTsdfMapConfigFromRosParam(node);
  esdf_config.esdf_voxel_size = tsdf_config.tsdf_voxel_size;
  esdf_config.esdf_voxels_per_side = tsdf_config.tsdf_voxels_per_side;

  return esdf_config;
}

inline EsdfIntegrator::Config getEsdfIntegratorConfigFromRosParam(
    const rclcpp::Node::SharedPtr& node) {
  EsdfIntegrator::Config esdf_integrator_config;

  TsdfIntegratorBase::Config tsdf_integrator_config =
      getTsdfIntegratorConfigFromRosParam(node);

  esdf_integrator_config.min_distance_m =
      tsdf_integrator_config.default_truncation_distance / 2.0;

  node->declare_parameter(
      "esdf_euclidean_distance", esdf_integrator_config.full_euclidean_distance);
  node->get_parameter(
      "esdf_euclidean_distance", esdf_integrator_config.full_euclidean_distance);
  node->declare_parameter(
      "esdf_max_distance_m", esdf_integrator_config.max_distance_m);
  node->get_parameter(
      "esdf_max_distance_m", esdf_integrator_config.max_distance_m);
  node->declare_parameter(
      "esdf_min_distance_m", esdf_integrator_config.min_distance_m);
  node->get_parameter(
      "esdf_min_distance_m", esdf_integrator_config.min_distance_m);
  node->declare_parameter(
      "esdf_default_distance_m", esdf_integrator_config.default_distance_m);
  node->get_parameter(
      "esdf_default_distance_m", esdf_integrator_config.default_distance_m);
  node->declare_parameter("esdf_min_diff_m", esdf_integrator_config.min_diff_m);
  node->get_parameter("esdf_min_diff_m", esdf_integrator_config.min_diff_m);
  node->declare_parameter(
      "clear_sphere_radius", esdf_integrator_config.clear_sphere_radius);
  node->get_parameter(
      "clear_sphere_radius", esdf_integrator_config.clear_sphere_radius);
  node->declare_parameter(
      "occupied_sphere_radius", esdf_integrator_config.occupied_sphere_radius);
  node->get_parameter(
      "occupied_sphere_radius", esdf_integrator_config.occupied_sphere_radius);
  node->declare_parameter(
      "esdf_add_occupied_crust", esdf_integrator_config.add_occupied_crust);
  node->get_parameter(
      "esdf_add_occupied_crust", esdf_integrator_config.add_occupied_crust);

  if (esdf_integrator_config.default_distance_m <
      esdf_integrator_config.max_distance_m) {
    esdf_integrator_config.default_distance_m =
        esdf_integrator_config.max_distance_m;
  }

  return esdf_integrator_config;
}

inline MeshIntegratorConfig getMeshIntegratorConfigFromRosParam(
    const rclcpp::Node::SharedPtr& node) {
  MeshIntegratorConfig mesh_integrator_config;

  node->declare_parameter("mesh_min_weight", mesh_integrator_config.min_weight);
  node->get_parameter("mesh_min_weight", mesh_integrator_config.min_weight);
  node->declare_parameter("mesh_use_color", mesh_integrator_config.use_color);
  node->get_parameter("mesh_use_color", mesh_integrator_config.use_color);

  return mesh_integrator_config;
}

inline OccupancyMap::Config getOccupancyMapConfigFromRosParam(
    const rclcpp::Node::SharedPtr& node) {
  OccupancyMap::Config occ_config;

  /**
   * Workaround for OS X on mac mini not having specializations for float
   * for some reason.
   */
  double voxel_size = occ_config.occupancy_voxel_size;
  int voxels_per_side = occ_config.occupancy_voxels_per_side;
  node->declare_parameter("occ_voxel_size", voxel_size);
  node->get_parameter("occ_voxel_size", voxel_size);
  node->declare_parameter(
      "occ_voxels_per_side", voxels_per_side);  // block size (unit: voxel)
  node->get_parameter("occ_voxels_per_side", voxels_per_side);
  if (!isPowerOfTwo(voxels_per_side)) {
    RCLCPP_ERROR(
        node->get_logger(),
        "voxels_per_side must be a power of 2, setting to default value");
    voxels_per_side = occ_config.occupancy_voxels_per_side;
  }

  occ_config.occupancy_voxel_size = static_cast<FloatingPoint>(voxel_size);
  occ_config.occupancy_voxels_per_side = voxels_per_side;

  return occ_config;
}

inline OccTsdfIntegrator::Config getOccTsdfIntegratorConfigFromRosParam(
    const rclcpp::Node::SharedPtr& node) {
  OccTsdfIntegrator::Config integrator_config;

  node->declare_parameter("occ_min_weight", integrator_config.min_weight);
  node->get_parameter("occ_min_weight", integrator_config.min_weight);

  node->declare_parameter(
      "occ_voxel_size_ratio", integrator_config.occ_voxel_size_ratio);
  node->get_parameter(
      "occ_voxel_size_ratio", integrator_config.occ_voxel_size_ratio);

  return integrator_config;
}

inline EsdfMap::Config getEsdfMapConfigFromOccMapRosParam(
    const rclcpp::Node::SharedPtr& node) {
  EsdfMap::Config esdf_config;

  const OccupancyMap::Config occ_config =
      getOccupancyMapConfigFromRosParam(node);
  esdf_config.esdf_voxel_size = occ_config.occupancy_voxel_size;
  esdf_config.esdf_voxels_per_side = occ_config.occupancy_voxels_per_side;

  return esdf_config;
}

inline TsdfMap::Config getTsdfMapConfigFromOccMapRosParam(
    const rclcpp::Node::SharedPtr& node) {
  TsdfMap::Config tsdf_config;

  const OccupancyMap::Config occ_config =
      getOccupancyMapConfigFromRosParam(node);
  tsdf_config.tsdf_voxel_size = occ_config.occupancy_voxel_size;
  tsdf_config.tsdf_voxels_per_side = occ_config.occupancy_voxels_per_side;

  return tsdf_config;
}

inline TsdfMap::Config getTsdfMapConfigFromEsdfMapRosParam(
    const rclcpp::Node::SharedPtr& node) {
  TsdfMap::Config tsdf_config;

  const EsdfMap::Config esdf_config = getEsdfMapConfigFromRosParam(node);
  tsdf_config.tsdf_voxel_size = esdf_config.esdf_voxel_size;
  tsdf_config.tsdf_voxels_per_side = esdf_config.esdf_voxels_per_side;

  return tsdf_config;
}

inline EsdfVoxfieldIntegrator::Config
getEsdfVoxfieldIntegratorConfigFromRosParam(
    const rclcpp::Node::SharedPtr& node) {
  EsdfVoxfieldIntegrator::Config esdf_integrator_config;

  int range_boundary_offset_x = esdf_integrator_config.range_boundary_offset(0);
  int range_boundary_offset_y = esdf_integrator_config.range_boundary_offset(1);
  int range_boundary_offset_z = esdf_integrator_config.range_boundary_offset(2);

  node->declare_parameter(
      "local_range_offset_x", range_boundary_offset_x);
  node->get_parameter("local_range_offset_x", range_boundary_offset_x);

  node->declare_parameter(
      "local_range_offset_y", range_boundary_offset_y);
  node->get_parameter("local_range_offset_y", range_boundary_offset_y);

  node->declare_parameter(
      "local_range_offset_z", range_boundary_offset_z);
  node->get_parameter("local_range_offset_z", range_boundary_offset_z);

  node->declare_parameter(
      "esdf_max_distance_m", esdf_integrator_config.max_distance_m);
  node->get_parameter(
      "esdf_max_distance_m", esdf_integrator_config.max_distance_m);

  node->declare_parameter(
      "esdf_default_distance_m", esdf_integrator_config.default_distance_m);
  node->get_parameter(
      "esdf_default_distance_m", esdf_integrator_config.default_distance_m);

  node->declare_parameter(
      "fix_band_distance_m",
      esdf_integrator_config.band_distance_m);  // NOLINT
  node->get_parameter(
      "fix_band_distance_m", esdf_integrator_config.band_distance_m);

  node->declare_parameter(
      "max_behind_surface_m", esdf_integrator_config.max_behind_surface_m);
  node->get_parameter(
      "max_behind_surface_m", esdf_integrator_config.max_behind_surface_m);
  // max_behind_surface_m should be at least sqrt(3) * truncation_dist

  node->declare_parameter("occ_min_weight", esdf_integrator_config.min_weight);
  node->get_parameter("occ_min_weight", esdf_integrator_config.min_weight);

  node->declare_parameter(
      "occ_voxel_size_ratio", esdf_integrator_config.occ_voxel_size_ratio);
  node->get_parameter(
      "occ_voxel_size_ratio", esdf_integrator_config.occ_voxel_size_ratio);

  node->declare_parameter("num_buckets", esdf_integrator_config.num_buckets);
  node->get_parameter("num_buckets", esdf_integrator_config.num_buckets);

  node->declare_parameter("patch_on", esdf_integrator_config.patch_on);
  node->get_parameter("patch_on", esdf_integrator_config.patch_on);

  node->declare_parameter("early_break", esdf_integrator_config.early_break);
  node->get_parameter("early_break", esdf_integrator_config.early_break);

  node->declare_parameter("finer_esdf_on", esdf_integrator_config.finer_esdf_on);
  node->get_parameter("finer_esdf_on", esdf_integrator_config.finer_esdf_on);

  esdf_integrator_config.range_boundary_offset(0) = range_boundary_offset_x;
  esdf_integrator_config.range_boundary_offset(1) = range_boundary_offset_y;
  esdf_integrator_config.range_boundary_offset(2) = range_boundary_offset_z;

  return esdf_integrator_config;
}

inline EsdfOccFiestaIntegrator::Config
getEsdfOccFiestaIntegratorConfigFromRosParam(
    const rclcpp::Node::SharedPtr& node) {  // NOLINT
  EsdfOccFiestaIntegrator::Config esdf_integrator_config;

  int range_boundary_offset_x = esdf_integrator_config.range_boundary_offset(0);
  int range_boundary_offset_y = esdf_integrator_config.range_boundary_offset(1);
  int range_boundary_offset_z = esdf_integrator_config.range_boundary_offset(2);

  // esdf_integrator_config.min_distance_m =
  //     tsdf_integrator_config.default_truncation_distance / 2.0;

  node->declare_parameter(
      "local_range_offset_x", range_boundary_offset_x);
  node->get_parameter("local_range_offset_x", range_boundary_offset_x);

  node->declare_parameter(
      "local_range_offset_y", range_boundary_offset_y);
  node->get_parameter("local_range_offset_y", range_boundary_offset_y);

  node->declare_parameter(
      "local_range_offset_z", range_boundary_offset_z);
  node->get_parameter("local_range_offset_z", range_boundary_offset_z);

  node->declare_parameter(
      "esdf_max_distance_m", esdf_integrator_config.max_distance_m);
  node->get_parameter(
      "esdf_max_distance_m", esdf_integrator_config.max_distance_m);

  node->declare_parameter(
      "esdf_default_distance_m", esdf_integrator_config.default_distance_m);
  node->get_parameter(
      "esdf_default_distance_m", esdf_integrator_config.default_distance_m);

  node->declare_parameter(
      "max_behind_surface_m", esdf_integrator_config.max_behind_surface_m);
  node->get_parameter(
      "max_behind_surface_m", esdf_integrator_config.max_behind_surface_m);
  // max_behind_surface_m should be at least sqrt(3) * truncation_dist

  node->declare_parameter("num_buckets", esdf_integrator_config.num_buckets);
  node->get_parameter("num_buckets", esdf_integrator_config.num_buckets);

  node->declare_parameter("patch_on", esdf_integrator_config.patch_on);
  node->get_parameter("patch_on", esdf_integrator_config.patch_on);

  node->declare_parameter("early_break", esdf_integrator_config.early_break);
  node->get_parameter("early_break", esdf_integrator_config.early_break);

  esdf_integrator_config.range_boundary_offset(0) = range_boundary_offset_x;
  esdf_integrator_config.range_boundary_offset(1) = range_boundary_offset_y;
  esdf_integrator_config.range_boundary_offset(2) = range_boundary_offset_z;

  return esdf_integrator_config;
}

inline EsdfOccEdtIntegrator::Config getEsdfEdtIntegratorConfigFromRosParam(
    const rclcpp::Node::SharedPtr& node) {
  EsdfOccEdtIntegrator::Config esdf_integrator_config;

  int range_boundary_offset_x = esdf_integrator_config.range_boundary_offset(0);
  int range_boundary_offset_y = esdf_integrator_config.range_boundary_offset(1);
  int range_boundary_offset_z = esdf_integrator_config.range_boundary_offset(2);

  // esdf_integrator_config.min_distance_m =
  //     tsdf_integrator_config.default_truncation_distance / 2.0;

  node->declare_parameter(
      "local_range_offset_x", range_boundary_offset_x);
  node->get_parameter("local_range_offset_x", range_boundary_offset_x);

  node->declare_parameter(
      "local_range_offset_y", range_boundary_offset_y);
  node->get_parameter("local_range_offset_y", range_boundary_offset_y);

  node->declare_parameter(
      "local_range_offset_z", range_boundary_offset_z);
  node->get_parameter("local_range_offset_z", range_boundary_offset_z);

  node->declare_parameter(
      "esdf_max_distance_m", esdf_integrator_config.max_distance_m);
  node->get_parameter(
      "esdf_max_distance_m", esdf_integrator_config.max_distance_m);

  node->declare_parameter(
      "esdf_default_distance_m", esdf_integrator_config.default_distance_m);
  node->get_parameter(
      "esdf_default_distance_m", esdf_integrator_config.default_distance_m);

  node->declare_parameter(
      "max_behind_surface_m", esdf_integrator_config.max_behind_surface_m);
  node->get_parameter(
      "max_behind_surface_m", esdf_integrator_config.max_behind_surface_m);
  // max_behind_surface_m should be at least sqrt(3) * truncation_dist

  node->declare_parameter("num_buckets", esdf_integrator_config.num_buckets);
  node->get_parameter("num_buckets", esdf_integrator_config.num_buckets);

  if (esdf_integrator_config.default_distance_m <
      esdf_integrator_config.max_distance_m) {
    esdf_integrator_config.default_distance_m =
        esdf_integrator_config.max_distance_m;
  }

  esdf_integrator_config.range_boundary_offset(0) = range_boundary_offset_x;
  esdf_integrator_config.range_boundary_offset(1) = range_boundary_offset_y;
  esdf_integrator_config.range_boundary_offset(2) = range_boundary_offset_z;

  return esdf_integrator_config;
}

}  // namespace voxblox

#endif  // VOXBLOX_ROS_ROS_PARAMS_H_
