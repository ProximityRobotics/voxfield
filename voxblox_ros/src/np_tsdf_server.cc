#include "voxblox_ros/np_tsdf_server.h"

#include <minkindr_conversions/kindr_msg.h>

#include "voxblox_ros/conversions.h"
#include "voxblox_ros/ros_params.h"

namespace voxblox {

NpTsdfServer::NpTsdfServer(const rclcpp::NodeOptions& options)
    : Node("np_tsdf_server", options),
      verbose_(true),
      world_frame_("world"),
      icp_corrected_frame_("icp_corrected"),
      pose_corrected_frame_("pose_corrected"),
      max_block_distance_from_body_(std::numeric_limits<FloatingPoint>::max()),
      slice_level_(0.5),
      use_freespace_pointcloud_(false),
      color_map_(new RainbowColorMap()),
      publish_pointclouds_on_update_(false),
      publish_slices_(false),
      publish_pointclouds_(false),
      publish_tsdf_map_(false),
      cache_mesh_(false),
      enable_icp_(false),
      accumulate_icp_corrections_(true),
      pointcloud_queue_size_(1),
      num_subscribers_tsdf_map_(0),
      min_time_between_msgs_(rclcpp::Duration::from_seconds(0.0)),
      last_msg_time_ptcloud_(this->get_clock()->now()),
      transformer_(nullptr) {}

void NpTsdfServer::init() {
  // Get all params from ROS
  TsdfMap::Config tsdf_config =
      getTsdfMapConfigFromRosParam(this->shared_from_this());
  NpTsdfIntegratorBase::Config integrator_config =
      getNpTsdfIntegratorConfigFromRosParam(this->shared_from_this());
  MeshIntegratorConfig mesh_config =
      getMeshIntegratorConfigFromRosParam(this->shared_from_this());
  ICP::Config icp_config = getICPConfigFromRosParam(this->shared_from_this());

  // All other construction after ROS params are parsed.
  constructorImpl(tsdf_config, integrator_config, mesh_config, icp_config);
}

NpTsdfServer::NpTsdfServer(
    const rclcpp::NodeOptions& options,
    const TsdfMap::Config& config,
    const NpTsdfIntegratorBase::Config& integrator_config,  // NOLINT
    const MeshIntegratorConfig& mesh_config)
    : Node("np_tsdf_server", options),
      verbose_(true),
      world_frame_("world"),
      icp_corrected_frame_("icp_corrected"),
      pose_corrected_frame_("pose_corrected"),
      max_block_distance_from_body_(std::numeric_limits<FloatingPoint>::max()),
      slice_level_(0.5),
      use_freespace_pointcloud_(false),
      color_map_(new RainbowColorMap()),
      publish_pointclouds_on_update_(false),
      publish_slices_(false),
      publish_pointclouds_(false),
      publish_tsdf_map_(false),
      cache_mesh_(false),
      enable_icp_(false),
      accumulate_icp_corrections_(true),
      pointcloud_queue_size_(1),
      num_subscribers_tsdf_map_(0),
      min_time_between_msgs_(rclcpp::Duration::from_seconds(0.0)),
      last_msg_time_ptcloud_(this->get_clock()->now()),
      transformer_(nullptr) {  // will construct below when safe
  ICP::Config icp_config = getICPConfigFromRosParam(this->shared_from_this());
  constructorImpl(config, integrator_config, mesh_config, icp_config);
}

void NpTsdfServer::constructorImpl(
    const TsdfMap::Config& config,
    const NpTsdfIntegratorBase::Config& integrator_config,
    const MeshIntegratorConfig& mesh_config, const ICP::Config& icp_config) {
  getServerConfigFromRosParam();

  this->declare_parameter("T_B_D", std::vector<double>{});
  this->declare_parameter("invert_T_B_D", false);
  this->declare_parameter("T_B_C", std::vector<double>{});
  this->declare_parameter("invert_T_B_C", false);
  this->declare_parameter("T_C_CH", std::vector<double>{});
  this->declare_parameter("invert_T_C_CH", false);

  // Construct Transformer with a node SharedPtr if possible.
  // Use shared_from_this() guarded by try/catch because shared_from_this()
  // requires the node to be owned by a shared_ptr. If that's not the case
  // at this point, fall back to leaving transformer_ null and warn.
  try {
    transformer_ = std::make_shared<Transformer>(this->shared_from_this());
  } catch (const std::bad_weak_ptr&) {
    RCLCPP_WARN(this->get_logger(),
                "NpTsdfServer constructed without shared_ptr ownership; Transformer not created. "
                "If running as a plain object, consider creating Transformer manually.");
    transformer_ = nullptr;
  }

  // Advertise topics.
  surface_pointcloud_pub_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(
          "surface_pointcloud", 1);
  tsdf_pointcloud_pub_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(
          "tsdf_pointcloud", 1);
  gsdf_pointcloud_pub_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(
          "gsdf_pointcloud", 1);
  occupancy_marker_pub_ =
      this->create_publisher<visualization_msgs::msg::MarkerArray>(
          "occupied_nodes", 1);
  tsdf_slice_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "tsdf_slice", 1);
  gsdf_slice_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "gsdf_slice", 1);

  // this->declare_parameter("pointcloud_queue_size", pointcloud_queue_size_);
  this->get_parameter(
      "pointcloud_queue_size", pointcloud_queue_size_);
  pointcloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "pointcloud", rclcpp::QoS(rclcpp::KeepLast(pointcloud_queue_size_)),
      [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        this->insertPointcloud(msg);
      });
 
  mesh_pub_ = this->create_publisher<voxblox_msgs::msg::Mesh>("mesh", 1);
 
  // Publishing/subscribing to a layer from another node (when using this as
  // a library, for example within a planner).
  tsdf_map_pub_ =
      this->create_publisher<voxblox_msgs::msg::Layer>("tsdf_map_out", 1);
  tsdf_map_sub_ = this->create_subscription<voxblox_msgs::msg::Layer>(
      "tsdf_map_in", rclcpp::QoS(1),
      [this](const voxblox_msgs::msg::Layer::ConstSharedPtr msg) {
        this->tsdfMapCallback(msg);
      });
  robot_model_pub_ =
      this->create_publisher<visualization_msgs::msg::Marker>("Robot_model", 100);
  this->declare_parameter("publish_tsdf_map", publish_tsdf_map_);
  this->get_parameter("publish_tsdf_map", publish_tsdf_map_);
 
  if (use_freespace_pointcloud_) {
    // points that are not inside an object, but may also not be on a surface.
    // These will only be used to mark freespace beyond the truncation distance.
    freespace_pointcloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "freespace_pointcloud", rclcpp::QoS(rclcpp::KeepLast(pointcloud_queue_size_)),
        [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
          this->insertFreespacePointcloud(msg);
        });
  }
 
  if (enable_icp_) {
    icp_transform_pub_ = this->create_publisher<geometry_msgs::msg::TransformStamped>(
        "icp_transform", 1);
    this->declare_parameter(
        "icp_corrected_frame", icp_corrected_frame_);
    this->get_parameter(
        "icp_corrected_frame", icp_corrected_frame_);
    this->declare_parameter(
        "pose_corrected_frame", pose_corrected_frame_);
    this->get_parameter(
        "pose_corrected_frame", pose_corrected_frame_);
  }
 
  // Initialize TSDF Map and integrator.
  tsdf_map_.reset(new TsdfMap(config));
 
  std::string method("merged");
  this->declare_parameter("method", method);
  this->get_parameter("method", method);
  if (method.compare("simple") == 0) {
    tsdf_integrator_.reset(new SimpleNpTsdfIntegrator(
        integrator_config, tsdf_map_->getTsdfLayerPtr()));
  } else if (method.compare("merged") == 0) {
    tsdf_integrator_.reset(new MergedNpTsdfIntegrator(
        integrator_config, tsdf_map_->getTsdfLayerPtr()));
  } else if (method.compare("fast") == 0) {
    tsdf_integrator_.reset(new FastNpTsdfIntegrator(
        integrator_config, tsdf_map_->getTsdfLayerPtr()));
  } else {
    tsdf_integrator_.reset(new SimpleNpTsdfIntegrator(
        integrator_config, tsdf_map_->getTsdfLayerPtr()));
  }

  mesh_layer_.reset(new MeshLayer(tsdf_map_->block_size()));
  mesh_integrator_.reset(new MeshIntegrator<TsdfVoxel>(
      mesh_config, tsdf_map_->getTsdfLayerPtr(), mesh_layer_.get()));
  icp_.reset(new ICP(icp_config));

  // Advertise services.
  generate_mesh_srv_ = this->create_service<std_srvs::srv::Empty>(
      "generate_mesh",
      [this](const std::shared_ptr<std_srvs::srv::Empty::Request> req,
             std::shared_ptr<std_srvs::srv::Empty::Response> res) {
        this->generateMeshCallback(req, res);
      });
  clear_map_srv_ = this->create_service<std_srvs::srv::Empty>(
      "clear_map",
      [this](const std::shared_ptr<std_srvs::srv::Empty::Request> req,
             std::shared_ptr<std_srvs::srv::Empty::Response> res) {
        this->clearMapCallback(req, res);
      });
  save_map_srv_ = this->create_service<voxblox_msgs::srv::FilePath>(
      "save_map",
      [this](const std::shared_ptr<voxblox_msgs::srv::FilePath::Request> req,
             std::shared_ptr<voxblox_msgs::srv::FilePath::Response> res) {
        this->saveMapCallback(req, res);
      });
  load_map_srv_ = this->create_service<voxblox_msgs::srv::FilePath>(
      "load_map",
      [this](const std::shared_ptr<voxblox_msgs::srv::FilePath::Request> req,
             std::shared_ptr<voxblox_msgs::srv::FilePath::Response> res) {
        this->loadMapCallback(req, res);
      });
  publish_pointclouds_srv_ = this->create_service<std_srvs::srv::Empty>(
      "publish_pointclouds",
      [this](const std::shared_ptr<std_srvs::srv::Empty::Request> req,
             std::shared_ptr<std_srvs::srv::Empty::Response> res) {
        this->publishPointcloudsCallback(req, res);
      });
  publish_tsdf_map_srv_ = this->create_service<std_srvs::srv::Empty>(
      "publish_map",
      [this](const std::shared_ptr<std_srvs::srv::Empty::Request> req,
             std::shared_ptr<std_srvs::srv::Empty::Response> res) {
        this->publishTsdfMapCallback(req, res);
      });
 
  // If set, use a timer to progressively integrate the mesh.
  double update_mesh_every_n_sec = 1.0f;
  this->declare_parameter(
      "update_mesh_every_n_sec", update_mesh_every_n_sec);
  this->get_parameter(
      "update_mesh_every_n_sec", update_mesh_every_n_sec);

  if (update_mesh_every_n_sec > 0.0) {
    update_mesh_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(update_mesh_every_n_sec),
        [this]() { this->updateMeshEvent(); });
  } else {
    update_mesh_every_n_ = static_cast<int>(-1.0 * update_mesh_every_n_sec);
  }

  double publish_map_every_n_sec = 1.0;
  this->declare_parameter(
      "publish_map_every_n_sec", publish_map_every_n_sec);
  this->get_parameter(
      "publish_map_every_n_sec", publish_map_every_n_sec);
 
  if (publish_map_every_n_sec > 0.0) {
    publish_map_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(publish_map_every_n_sec),
        [this]() { this->publishMapEvent(); });
  }
}

void NpTsdfServer::getServerConfigFromRosParam() {
  // Before subscribing, determine minimum time between messages.
  // 0 by default.
  double min_time_between_msgs_sec = 0.0;
  this->declare_parameter(
      "min_time_between_msgs_sec", min_time_between_msgs_sec);
  this->get_parameter(
      "min_time_between_msgs_sec", min_time_between_msgs_sec);
  min_time_between_msgs_ = rclcpp::Duration::from_seconds(min_time_between_msgs_sec);

  this->declare_parameter(
      "max_block_distance_from_body", max_block_distance_from_body_);
  this->get_parameter(
      "max_block_distance_from_body", max_block_distance_from_body_);
  this->declare_parameter("slice_level", slice_level_);
  this->get_parameter("slice_level", slice_level_);
  this->declare_parameter("world_frame", world_frame_);
  this->get_parameter("world_frame", world_frame_);
  this->declare_parameter("sensor_frame", sensor_frame_);
  this->get_parameter("sensor_frame", sensor_frame_);
  this->declare_parameter(
      "publish_pointclouds_on_update", publish_pointclouds_on_update_);
  this->get_parameter(
      "publish_pointclouds_on_update", publish_pointclouds_on_update_);
  this->declare_parameter("publish_slices", publish_slices_);
  this->get_parameter("publish_slices", publish_slices_);
  this->declare_parameter(
      "publish_pointclouds", publish_pointclouds_);
  this->get_parameter(
      "publish_pointclouds", publish_pointclouds_);
  this->declare_parameter(
      "use_freespace_pointcloud", use_freespace_pointcloud_);
  this->get_parameter(
      "use_freespace_pointcloud", use_freespace_pointcloud_);
  this->declare_parameter(
      "pointcloud_queue_size", pointcloud_queue_size_);
  this->get_parameter(
      "pointcloud_queue_size", pointcloud_queue_size_);
  this->declare_parameter("enable_icp", enable_icp_);
  this->get_parameter("enable_icp", enable_icp_);
  this->declare_parameter(
      "accumulate_icp_corrections", accumulate_icp_corrections_);
  this->get_parameter(
      "accumulate_icp_corrections", accumulate_icp_corrections_);

  // Logging
  this->declare_parameter("verbose", verbose_);
  this->get_parameter("verbose", verbose_);
  this->declare_parameter("timing", timing_);
  this->get_parameter("timing", timing_);

  // Sensor specific
  this->declare_parameter("sensor_is_lidar", sensor_is_lidar_);
  this->get_parameter("sensor_is_lidar", sensor_is_lidar_);
  this->declare_parameter("width", width_);
  this->get_parameter("width", width_);
  this->declare_parameter("height", height_);
  this->get_parameter("height", height_);
  this->declare_parameter(
      "smooth_thre_ratio", smooth_thre_ratio_);
  this->get_parameter(
      "smooth_thre_ratio", smooth_thre_ratio_);
  this->declare_parameter(
      "min_z", min_z_);
  this->get_parameter(
      "min_z", min_z_);
  this->declare_parameter(
      "min_dist", min_dist_);
  this->get_parameter(
      "min_dist", min_dist_);

  if (sensor_is_lidar_) {
    this->declare_parameter("fov_up", fov_up_);
    this->get_parameter("fov_up", fov_up_);
    this->declare_parameter("fov_down", fov_down_);
    this->get_parameter("fov_down", fov_down_);
    float fov = std::abs(fov_down_) + std::abs(fov_up_);
    fov_down_rad_ = fov_down_ / 180.0f * M_PI;
    fov_rad_ = fov / 180.0f * M_PI;
  } else {
    this->declare_parameter("vx", vx_);
    this->get_parameter("vx", vx_);
    this->declare_parameter("vy", vy_);
    this->get_parameter("vy", vy_);
    this->declare_parameter("fx", fx_);
    this->get_parameter("fx", fx_);
    this->declare_parameter("fy", fy_);
    this->get_parameter("fy", fy_);
  }

  // Robot model related
  this->declare_parameter(
      "publish_robot_model", publish_robot_model_);
  this->get_parameter(
      "publish_robot_model", publish_robot_model_);
  this->declare_parameter("robot_model_file", robot_model_file_);
  this->get_parameter("robot_model_file", robot_model_file_);
  this->declare_parameter(
      "robot_model_scale", robot_model_scale_);
  this->get_parameter(
      "robot_model_scale", robot_model_scale_);

  // Mesh settings.
  this->declare_parameter("mesh_filename", mesh_filename_);
  this->get_parameter("mesh_filename", mesh_filename_);
  std::string color_mode("");
  this->declare_parameter("color_mode", color_mode);
  this->get_parameter("color_mode", color_mode);
  color_mode_ = getColorModeFromString(color_mode);

  // Color map for intensity pointclouds.
  std::string intensity_colormap("rainbow");
  float intensity_max_value = kDefaultMaxIntensity;
  this->declare_parameter(
      "intensity_colormap", intensity_colormap);
  this->get_parameter(
      "intensity_colormap", intensity_colormap);
  this->declare_parameter(
      "intensity_max_value", intensity_max_value);
  this->get_parameter(
      "intensity_max_value", intensity_max_value);

  // Default set in constructor.
  if (intensity_colormap == "rainbow") {
    color_map_.reset(new RainbowColorMap());
  } else if (intensity_colormap == "inverse_rainbow") {
    color_map_.reset(new InverseRainbowColorMap());
  } else if (intensity_colormap == "grayscale") {
    color_map_.reset(new GrayscaleColorMap());
  } else if (intensity_colormap == "inverse_grayscale") {
    color_map_.reset(new InverseGrayscaleColorMap());
  } else if (intensity_colormap == "ironbow") {
    color_map_.reset(new IronbowColorMap());
  } else {
    RCLCPP_ERROR_STREAM(this->get_logger(), "Invalid color map: " << intensity_colormap);
  }
  color_map_->setMaxValue(intensity_max_value);
}

void NpTsdfServer::processPointCloudMessageAndInsert(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr& pointcloud_msg,
    const Transformation& T_G_C, const bool is_freespace_pointcloud) {
  timing::Timer ptcloud_timer("preprocess/input");
  // Convert the PCL pointcloud into our awesome format.
  // Horrible hack fix to fix color parsing colors in PCL.
  bool color_pointcloud = false;
  bool has_intensity = false;
  bool has_label = false;

  // Make a local mutable copy of the incoming message so we can (optionally)
  // tweak field datatypes for PCL conversions without modifying the original.
  sensor_msgs::msg::PointCloud2 pc_copy = *pointcloud_msg;
  for (size_t d = 0; d < pc_copy.fields.size(); ++d) {
    if (pc_copy.fields[d].name == std::string("rgb")) {
      // PCL expects the 'rgb' field to be FLOAT32 in many conversions.
      pc_copy.fields[d].datatype = sensor_msgs::msg::PointField::FLOAT32;
      color_pointcloud = true;
    } else if (pc_copy.fields[d].name == std::string("intensity")) {
      has_intensity = true;
    } else if (pc_copy.fields[d].name == std::string("label")) {
      has_label = true;
    }
  }

  Pointcloud points_C;
  Pointcloud normals_C;
  Colors colors;
  Labels labels;

  // Convert differently depending on RGB or I type.
  if (has_label) {
    pcl::PointCloud<pcl::PointXYZRGBL>::Ptr pointcloud_pcl(
        new pcl::PointCloud<pcl::PointXYZRGBL>());
    // pointcloud_pcl is modified below:
    pcl::fromROSMsg(pc_copy, *pointcloud_pcl);
    convertPointcloud(
        *pointcloud_pcl, color_map_, &points_C, &colors, &labels, true);
    pointcloud_pcl.reset(new pcl::PointCloud<pcl::PointXYZRGBL>());
  } else if (color_pointcloud) {
    pcl::PointCloud<pcl::PointXYZRGB> pointcloud_pcl;
    // pointcloud_pcl is modified below:
    pcl::fromROSMsg(pc_copy, pointcloud_pcl);
    convertPointcloud(pointcloud_pcl, color_map_, &points_C, &colors);
  } else if (has_intensity) {
    pcl::PointCloud<pcl::PointXYZI> pointcloud_pcl;
    // pointcloud_pcl is modified below:
    pcl::fromROSMsg(pc_copy, pointcloud_pcl);
    convertPointcloud(pointcloud_pcl, color_map_, &points_C, &colors);
  } else {
    pcl::PointCloud<pcl::PointXYZ> pointcloud_pcl;
    // pointcloud_pcl is modified below:
    pcl::fromROSMsg(pc_copy, pointcloud_pcl);
    convertPointcloud(pointcloud_pcl, color_map_, &points_C, &colors);
  }
  ptcloud_timer.Stop();

  // calculate point-wise normal
  timing::Timer range_pre_timer("preprocess/normal_estimation");
  // Preprocess the point cloud: convert to range images
  cv::Mat vertex_map = cv::Mat::zeros(height_, width_, CV_32FC3);
  cv::Mat depth_image(vertex_map.size(), CV_32FC1, -1.0);
  cv::Mat color_image = cv::Mat::zeros(vertex_map.size(), CV_8UC3);
  projectPointCloudToImage(
      points_C, colors, vertex_map, depth_image, color_image, min_z_, min_dist_);
  cv::Mat normal_image = computeNormalImage(vertex_map, depth_image);
  // Back project to point cloud from range images
  points_C = extractPointCloud(vertex_map, depth_image);
  normals_C = extractNormals(normal_image, depth_image);
  colors = extractColors(color_image, depth_image);
  
  range_pre_timer.Stop();

  // ICP based pose refinement
  Transformation T_G_C_refined = T_G_C;
  if (enable_icp_) {
    timing::Timer icp_timer("icp");
    if (!accumulate_icp_corrections_) {
      icp_corrected_transform_.setIdentity();
    }
    static Transformation T_offset;
    const size_t num_icp_updates = icp_->runICP(
        tsdf_map_->getTsdfLayer(), points_C, icp_corrected_transform_ * T_G_C,
        &T_G_C_refined);
    if (verbose_) {
      RCLCPP_INFO(
          this->get_logger(), "ICP refinement performed %zu successful update steps",
          num_icp_updates);
    }
    icp_corrected_transform_ = T_G_C_refined * T_G_C.inverse();

    if (!icp_->refiningRollPitch()) {
      // its already removed internally but small floating point errors can
      // build up if accumulating transforms
      Transformation::Vector6 T_vec = icp_corrected_transform_.log();
      T_vec[3] = 0.0;
      T_vec[4] = 0.0;
      icp_corrected_transform_ = Transformation::exp(T_vec);
    }

    // Publish transforms as TransformStamped messages using kindr->msg helper.
    geometry_msgs::msg::TransformStamped icp_transform_msg;
    geometry_msgs::msg::TransformStamped pose_transform_msg;
    tf::transformKindrToMsg(icp_corrected_transform_.cast<double>(), &icp_transform_msg.transform);
    tf::transformKindrToMsg(T_G_C.cast<double>(), &pose_transform_msg.transform);
    icp_transform_msg.header.stamp = pointcloud_msg->header.stamp;
    icp_transform_msg.header.frame_id = world_frame_;
    icp_transform_msg.child_frame_id = icp_corrected_frame_;
    pose_transform_msg.header.stamp = pointcloud_msg->header.stamp;
    pose_transform_msg.header.frame_id = icp_corrected_frame_;
    pose_transform_msg.child_frame_id = pose_corrected_frame_;
    tf_broadcaster_->sendTransform(icp_transform_msg);
    tf_broadcaster_->sendTransform(pose_transform_msg);

    // Also publish on the transform topic for consumers.
    icp_transform_pub_->publish(icp_transform_msg);

    icp_timer.Stop();
  }

  if (verbose_) {
    RCLCPP_INFO(this->get_logger(), "Integrating a pointcloud with %lu points.", points_C.size());
  }

  rclcpp::Time start = this->now();
  // non-projective TSDF integration
  integratePointcloud(
      T_G_C_refined, points_C, normals_C, colors, is_freespace_pointcloud);
  rclcpp::Time end = this->now();
  if (verbose_) {
    RCLCPP_INFO(
        this->get_logger(), "Finished integrating in %f seconds, have %lu blocks.",
        (end - start).seconds(),
        tsdf_map_->getTsdfLayer().getNumberOfAllocatedBlocks());
  }
  // mesh reconstruction with the counter interval
  if (update_mesh_every_n_ > 0 && frame_count_ != 0 &&
      frame_count_ % update_mesh_every_n_ == 0) {
    updateMesh();
  }

  // timing::Timer block_remove_timer("remove_distant_blocks");
  tsdf_map_->getTsdfLayerPtr()->removeDistantBlocks(
      T_G_C.getPosition(), max_block_distance_from_body_);
  mesh_layer_->clearDistantMesh(
      T_G_C.getPosition(), max_block_distance_from_body_);
  // block_remove_timer.Stop();

  publishRobotMesh(T_G_C_refined);

  // Callback for inheriting classes.
  newPoseCallback(T_G_C);
}

void NpTsdfServer::publishRobotMesh(const Transformation& T_G_C) {
  // publish the robot model with the pose
  visualization_msgs::msg::Marker robot_model;
  robot_model.header.frame_id = world_frame_;
  robot_model.header.stamp = this->now();
  robot_model.mesh_resource = "file://" + robot_model_file_;
  robot_model.mesh_use_embedded_materials = true;
  robot_model.scale.x = robot_model.scale.y = robot_model.scale.z =
      robot_model_scale_;
  robot_model.lifetime = rclcpp::Duration::from_seconds(0);
  robot_model.action = visualization_msgs::msg::Marker::MODIFY;
  robot_model.color.a = robot_model.color.r = robot_model.color.g =
      robot_model.color.b = 1.;
  robot_model.type = visualization_msgs::msg::Marker::MESH_RESOURCE;

  // Change to horizontal camera frame
  Transformation model_T;  // Default constructor creates identity
  if (transformer_) model_T = transformer_->getModelTransform();
  Transformation T_G_CH = T_G_C * model_T;
  Eigen::Quaternionf quatrot = T_G_CH.getEigenQuaternion();
  Point quat_vec = quatrot.vec();
  robot_model.pose.orientation.x = quat_vec(0);
  robot_model.pose.orientation.y = quat_vec(1);
  robot_model.pose.orientation.z = quat_vec(2);
  robot_model.pose.orientation.w = quatrot.w();
  Point translation = T_G_CH.getPosition();
  robot_model.pose.position.x = translation(0);
  robot_model.pose.position.y = translation(1);
  robot_model.pose.position.z = translation(2);
  robot_model_pub_->publish(robot_model);
}

// Checks if we can get the next message from queue.
bool NpTsdfServer::getNextPointcloudFromQueue(
    std::queue<sensor_msgs::msg::PointCloud2::ConstSharedPtr>* queue,
    sensor_msgs::msg::PointCloud2::ConstSharedPtr* pointcloud_msg, Transformation* T_G_C) {
   const size_t kMaxQueueSize = 10;
   if (queue->empty()) {
     return false;
   }
  *pointcloud_msg = queue->front();
  // Convert header stamp to rclcpp::Time for lookup.
  rclcpp::Time msg_time((*pointcloud_msg)->header.stamp);
  if (transformer_ && transformer_->lookupTransform(
          sensor_frame_, world_frame_, msg_time, T_G_C)) {
    queue->pop();
    return true;
  } else {
     if (queue->size() >= kMaxQueueSize) {
       RCLCPP_ERROR_THROTTLE(
           this->get_logger(), *this->get_clock(), 60,
           "Input pointcloud queue getting too long! Dropping "
           "some pointclouds. Either unable to look up transform "
           "timestamps or the processing is taking too long.");
       while (queue->size() >= kMaxQueueSize) {
         queue->pop();
       }
     }
   }
   return false;
 }
 
 void NpTsdfServer::insertPointcloud(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr& pointcloud_msg_in) {
  if (rclcpp::Time(pointcloud_msg_in->header.stamp, this->get_clock()->get_clock_type()) -
          last_msg_time_ptcloud_ >
      min_time_between_msgs_) {
    last_msg_time_ptcloud_ =
        rclcpp::Time(pointcloud_msg_in->header.stamp, this->get_clock()->get_clock_type());
    pointcloud_queue_.push(pointcloud_msg_in);
  }

  Transformation T_G_C;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr pointcloud_msg;
   bool processed_any = false;
   while (
       getNextPointcloudFromQueue(&pointcloud_queue_, &pointcloud_msg, &T_G_C)) {
     constexpr bool is_freespace_pointcloud = false;
     // main processing entrance
     processPointCloudMessageAndInsert(
         pointcloud_msg, T_G_C, is_freespace_pointcloud);
     processed_any = true;
   }
 
   if (!processed_any) {
     return;
   }
 
   if (publish_pointclouds_on_update_) {
     publishPointclouds();
   }
 
   if (timing_)
     RCLCPP_INFO_STREAM(
         this->get_logger(), "Frame [" << frame_count_ << "] timings: " << std::endl
                   << timing::Timing::Print());
   if (verbose_)
     RCLCPP_INFO_STREAM(
         this->get_logger(), "Layer memory: " << tsdf_map_->getTsdfLayer().getMemorySize());
  frame_count_++;
 }
 
 void NpTsdfServer::insertFreespacePointcloud(
     const sensor_msgs::msg::PointCloud2::ConstSharedPtr& pointcloud_msg_in) {
   if (rclcpp::Time(pointcloud_msg_in->header.stamp) - last_msg_time_freespace_ptcloud_ >
       min_time_between_msgs_) {
     last_msg_time_freespace_ptcloud_ = pointcloud_msg_in->header.stamp;
     // So we have to process the queue anyway... Push this back.
     freespace_pointcloud_queue_.push(pointcloud_msg_in);
   }
 
   Transformation T_G_C;
   sensor_msgs::msg::PointCloud2::ConstSharedPtr pointcloud_msg;
   while (getNextPointcloudFromQueue(
       &freespace_pointcloud_queue_, &pointcloud_msg, &T_G_C)) {
     constexpr bool is_freespace_pointcloud = true;
     processPointCloudMessageAndInsert(
         pointcloud_msg, T_G_C, is_freespace_pointcloud);
   }
 }
 
 void NpTsdfServer::integratePointcloud(
     const Transformation& T_G_C, const Pointcloud& points_C,
     const Pointcloud& normals_C, const Colors& colors,
     const bool is_freespace_pointcloud) {
   CHECK_EQ(points_C.size(), colors.size());
   CHECK_EQ(points_C.size(), normals_C.size());
   tsdf_integrator_->integratePointCloud(
       T_G_C, points_C, normals_C, colors, is_freespace_pointcloud);
 }

void NpTsdfServer::publishAllUpdatedTsdfVoxels() {
  // Create a pointcloud with distance = intensity.
  pcl::PointCloud<pcl::PointXYZI> pointcloud_d;
  createDistancePointcloudFromTsdfLayer(
      tsdf_map_->getTsdfLayer(), &pointcloud_d);
  sensor_msgs::msg::PointCloud2 pointcloud_msg_d;
  pcl::toROSMsg(pointcloud_d, pointcloud_msg_d);
  pointcloud_msg_d.header.frame_id = world_frame_;
  tsdf_pointcloud_pub_->publish(pointcloud_msg_d);

  // Create a pointcloud with gradient direction = intensity.
  pcl::PointCloud<pcl::PointXYZI> pointcloud_g;
  createGradientPointcloudFromTsdfLayer(
      tsdf_map_->getTsdfLayer(), &pointcloud_g);
  sensor_msgs::msg::PointCloud2 pointcloud_msg_g;
  pcl::toROSMsg(pointcloud_g, pointcloud_msg_g);
  pointcloud_msg_g.header.frame_id = world_frame_;
  gsdf_pointcloud_pub_->publish(pointcloud_msg_g);
}

void NpTsdfServer::publishTsdfSurfacePoints() {
  pcl::PointCloud<pcl::PointXYZRGB> pointcloud;
  const float surface_distance_thresh =
      tsdf_map_->getTsdfLayer().voxel_size() * 0.75;
  createSurfacePointcloudFromTsdfLayer(
      tsdf_map_->getTsdfLayer(), surface_distance_thresh, &pointcloud);

  sensor_msgs::msg::PointCloud2 surface_msg;
  pcl::toROSMsg(pointcloud, surface_msg);
  surface_msg.header.frame_id = world_frame_;
  surface_pointcloud_pub_->publish(surface_msg);
}

void NpTsdfServer::publishTsdfOccupiedNodes() {
  visualization_msgs::msg::MarkerArray marker_array;
  createOccupancyBlocksFromTsdfLayer(
      tsdf_map_->getTsdfLayer(), world_frame_, &marker_array);
  occupancy_marker_pub_->publish(marker_array);
}

// Publish not only the tsdf value but also the signe distance
// gradient direction
void NpTsdfServer::publishSlices() {
  pcl::PointCloud<pcl::PointXYZI> pointcloud_d;
  createDistancePointcloudFromTsdfLayerSlice(
      tsdf_map_->getTsdfLayer(), 2, slice_level_, &pointcloud_d);
  
  sensor_msgs::msg::PointCloud2 pointcloud_msg_d;
  pcl::toROSMsg(pointcloud_d, pointcloud_msg_d);
  pointcloud_msg_d.header.frame_id = world_frame_;
  tsdf_slice_pub_->publish(pointcloud_msg_d);

  pcl::PointCloud<pcl::PointXYZI> pointcloud_g;
  createGradientPointcloudFromTsdfLayerSlice(
      tsdf_map_->getTsdfLayer(), 2, slice_level_, &pointcloud_g);
  
  sensor_msgs::msg::PointCloud2 pointcloud_msg_g;
  pcl::toROSMsg(pointcloud_g, pointcloud_msg_g);
  pointcloud_msg_g.header.frame_id = world_frame_;
  gsdf_slice_pub_->publish(pointcloud_msg_g);
}

void NpTsdfServer::publishMap(bool reset_remote_map) {
  if (!publish_tsdf_map_) {
    return;
  }
  size_t subscribers = this->tsdf_map_pub_->get_subscription_count();
  if (subscribers > 0) {
    if (num_subscribers_tsdf_map_ < subscribers) {
      // Always reset the remote map and send all when a new subscriber
      // subscribes. A bit of overhead for other subscribers, but better than
      // inconsistent map states.
      reset_remote_map = true;
    }
    const bool only_updated = !reset_remote_map;
    timing::Timer publish_map_timer("map/publish_tsdf");
    voxblox_msgs::msg::Layer layer_msg;
    serializeLayerAsMsg<TsdfVoxel>(
        this->tsdf_map_->getTsdfLayer(), only_updated, &layer_msg);
    if (reset_remote_map) {
      layer_msg.action = static_cast<uint8_t>(MapDerializationAction::kReset);
    }
    this->tsdf_map_pub_->publish(layer_msg);
    publish_map_timer.Stop();
  }
  num_subscribers_tsdf_map_ = subscribers;
}

void NpTsdfServer::publishPointclouds() {
  // Combined function to publish all possible pointcloud messages -- surface
  // pointclouds, updated points, and occupied points.
  publishAllUpdatedTsdfVoxels();
  publishTsdfSurfacePoints();
  publishTsdfOccupiedNodes();
  if (publish_slices_) {
    publishSlices();
  }
}

void NpTsdfServer::updateMesh() {
  if (verbose_) {
    RCLCPP_INFO(this->get_logger(), "Updating mesh.");
  }

  timing::Timer generate_mesh_timer("mesh/update");
  constexpr bool only_mesh_updated_blocks = true;
  constexpr bool clear_updated_flag = true;
  mesh_integrator_->generateMesh(only_mesh_updated_blocks, clear_updated_flag);
  generate_mesh_timer.Stop();

  timing::Timer publish_mesh_timer("mesh/publish");

  voxblox_msgs::msg::Mesh mesh_msg;
  generateVoxbloxMeshMsg(mesh_layer_, color_mode_, &mesh_msg);
  mesh_msg.header.frame_id = world_frame_;
  mesh_pub_->publish(mesh_msg);

  if (cache_mesh_) {
    cached_mesh_msg_ = mesh_msg;
  }

  publish_mesh_timer.Stop();

  if (publish_pointclouds_ && !publish_pointclouds_on_update_) {
    publishPointclouds();
  }
}

bool NpTsdfServer::generateMesh() {
  timing::Timer generate_mesh_timer("mesh/generate");
  const bool clear_mesh = true;
  if (clear_mesh) {
    constexpr bool only_mesh_updated_blocks = false;
    constexpr bool clear_updated_flag = true;
    mesh_integrator_->generateMesh(
        only_mesh_updated_blocks, clear_updated_flag);
  } else {
    constexpr bool only_mesh_updated_blocks = true;
    constexpr bool clear_updated_flag = true;
    mesh_integrator_->generateMesh(
        only_mesh_updated_blocks, clear_updated_flag);
  }
  generate_mesh_timer.Stop();

  timing::Timer publish_mesh_timer("mesh/publish");
  voxblox_msgs::msg::Mesh mesh_msg;
  generateVoxbloxMeshMsg(mesh_layer_, color_mode_, &mesh_msg);
  mesh_msg.header.frame_id = world_frame_;
  mesh_pub_->publish(mesh_msg);

  publish_mesh_timer.Stop();

  if (!mesh_filename_.empty()) {
    timing::Timer output_mesh_timer("mesh/output");
    const bool success = outputMeshLayerAsPly(mesh_filename_, *mesh_layer_);
    output_mesh_timer.Stop();
    if (success) {
      RCLCPP_INFO(this->get_logger(), "Output file as PLY: %s", mesh_filename_.c_str());
    } else {
      RCLCPP_INFO(this->get_logger(), "Failed to output mesh as PLY: %s", mesh_filename_.c_str());
    }
  }

  if (timing_)
    RCLCPP_INFO_STREAM(this->get_logger(), "Mesh Timings: " << std::endl << timing::Timing::Print());
  return true;
}

bool NpTsdfServer::saveMap(const std::string& file_path) {
  // Inheriting classes should add saving other layers to this function.
  return io::SaveLayer(tsdf_map_->getTsdfLayer(), file_path);
}

bool NpTsdfServer::loadMap(const std::string& file_path) {
  // Inheriting classes should add other layers to load, as this will only
  // load
  // the TSDF layer.
  constexpr bool kMulitpleLayerSupport = true;
  bool success = io::LoadBlocksFromFile(
      file_path, Layer<TsdfVoxel>::BlockMergingStrategy::kReplace,
      kMulitpleLayerSupport, tsdf_map_->getTsdfLayerPtr());
  if (success) {
    LOG(INFO) << "Successfully loaded TSDF layer.";
  }
  return success;
}

void NpTsdfServer::clearMapCallback(
    const std::shared_ptr<std_srvs::srv::Empty::Request> /*request*/, std::shared_ptr<std_srvs::srv::Empty::Response>
    /*response*/) {  // NOLINT
  clear();
}

void NpTsdfServer::generateMeshCallback(
    const std::shared_ptr<std_srvs::srv::Empty::Request> /*request*/, std::shared_ptr<std_srvs::srv::Empty::Response>
    /*response*/) {  // NOLINT
  generateMesh();
}

void NpTsdfServer::saveMapCallback(
    const std::shared_ptr<voxblox_msgs::srv::FilePath::Request> request, std::shared_ptr<voxblox_msgs::srv::FilePath::Response>
    /*response*/) {  // NOLINT
  saveMap(request->file_path);
}

void NpTsdfServer::loadMapCallback(
    const std::shared_ptr<voxblox_msgs::srv::FilePath::Request> request, std::shared_ptr<voxblox_msgs::srv::FilePath::Response>
    /*response*/) {  // NOLINT
  loadMap(request->file_path);
}

void NpTsdfServer::publishPointcloudsCallback(
    const std::shared_ptr<std_srvs::srv::Empty::Request> /*request*/, std::shared_ptr<std_srvs::srv::Empty::Response>
    /*response*/) {  // NOLINT
  publishPointclouds();
}

void NpTsdfServer::publishTsdfMapCallback(
    const std::shared_ptr<std_srvs::srv::Empty::Request> /*request*/, std::shared_ptr<std_srvs::srv::Empty::Response>
    /*response*/) {  // NOLINT
  publishMap();
}

void NpTsdfServer::updateMeshEvent() {
  updateMesh();
}

void NpTsdfServer::publishMapEvent() {
  publishMap();
}

void NpTsdfServer::clear() {
  tsdf_map_->getTsdfLayerPtr()->removeAllBlocks();
  mesh_layer_->clear();

  // Publish a message to reset the map to all subscribers.
  if (publish_tsdf_map_) {
    constexpr bool kResetRemoteMap = true;
    publishMap(kResetRemoteMap);
  }
}

void NpTsdfServer::tsdfMapCallback(const voxblox_msgs::msg::Layer::ConstSharedPtr& layer_msg) {
  timing::Timer receive_map_timer("map/receive_tsdf");

  bool success =
      deserializeMsgToLayer<TsdfVoxel>(*layer_msg, tsdf_map_->getTsdfLayerPtr());

  if (!success) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 10, "Got an invalid TSDF map message!");
  } else {
    RCLCPP_INFO_ONCE(this->get_logger(), "Got an TSDF map from ROS topic!");
    if (publish_pointclouds_on_update_) {
      publishPointclouds();
    }
  }
}

bool NpTsdfServer::projectPointCloudToImage(
    const Pointcloud& points_C, const Colors& colors,
    cv::Mat& vertex_map,   // corresponding point // NOLINT
    cv::Mat& depth_image,  // Float depth image (CV_32FC1). // NOLINT
    cv::Mat& color_image,
    float min_z, 
    float min_d) const {
  // TODO(py): consider to calculate in parallel to speed up
  for (size_t i = 0; i < points_C.size(); i++) {
    int u, v;
    float depth;
    if (sensor_is_lidar_)
      depth = projectPointToImageLiDAR(points_C[i], &u, &v);
    else
      depth = projectPointToImageCamera(points_C[i], &u, &v);
    if (depth > min_d && points_C[i].z() > min_z) {
      float old_depth = depth_image.at<float>(v, u);
      // save only nearest point for each pixel
      if (old_depth <= 0.0 || old_depth > depth) {
        for (int k = 0; k <= 2; k++) {
          vertex_map.at<cv::Vec3f>(v, u)[k] = points_C[i](k);
        }
        depth_image.at<float>(v, u) = depth;
        // BGR default order
        color_image.at<cv::Vec3b>(v, u)[0] = colors[i].b;
        color_image.at<cv::Vec3b>(v, u)[1] = colors[i].g;
        color_image.at<cv::Vec3b>(v, u)[2] = colors[i].r;
      }
    }
  }
  return false;
}

// point should be in the LiDAR's coordinate system
float NpTsdfServer::projectPointToImageLiDAR(
    const Point& p_C, int* u, int* v) const {
  // All values are ceiled and floored to guarantee that the resulting points
  // will be valid for any integer conversion.
  float depth =
      std::sqrt(p_C.x() * p_C.x() + p_C.y() * p_C.y() + p_C.z() * p_C.z());
  float yaw = std::atan2(p_C.y(), p_C.x());
  float pitch = std::asin(p_C.z() / depth);
  // projections in image coordinates (percentage)
  float proj_x = 0.5 * (yaw / M_PI + 1.0);
  float proj_y = 1.0 - (pitch - fov_down_rad_) / fov_rad_;
  // scale to image size
  proj_x *= width_;
  proj_y *= height_;
  // round for integer index
  CHECK_NOTNULL(u);
  *u = std::round(proj_x);
  if (*u == width_)
    *u = 0;

  CHECK_NOTNULL(v);
  *v = std::round(proj_y);
  if (std::ceil(proj_y) > height_ - 1 || std::floor(proj_y) < 0) {
    return (-1.0);
  }
  return depth;
}

bool NpTsdfServer::projectPointToImageCamera(
    const Point& p_C, int* u, int* v) const {
  CHECK_NOTNULL(u);
  *u = std::round(p_C.x() * fx_ / p_C.z() + vx_);
  if (*u >= width_ || *u < 0) {
    return false;
  }
  CHECK_NOTNULL(v);
  *v = std::round(p_C.y() * fy_ / p_C.z() + vy_);
  if (*v >= height_ || *v < 0) {
    return false;
  }
  return true;
}

cv::Mat NpTsdfServer::computeNormalImage(
    const cv::Mat& vertex_map, const cv::Mat& depth_image) const {
  cv::Mat normal_image(depth_image.size(), CV_32FC3, 0.0);
  for (int u = 0; u < width_; u++) {
    for (int v = 0; v < height_; v++) {
      Point p;
      p << vertex_map.at<cv::Vec3f>(v, u)[0], vertex_map.at<cv::Vec3f>(v, u)[1],
          vertex_map.at<cv::Vec3f>(v, u)[2];

      float d_p = depth_image.at<float>(v, u);
      // sign of the normal vector
      float sign = 1.0;

      if (d_p > 0) {
        // neighbor x (in ring)
        int n_x_u;
        if (u == width_ - 1)
          n_x_u = 0;
        else
          n_x_u = u + 1;
        Point n_x;
        n_x << vertex_map.at<cv::Vec3f>(v, n_x_u)[0],
            vertex_map.at<cv::Vec3f>(v, n_x_u)[1],
            vertex_map.at<cv::Vec3f>(v, n_x_u)[2];
        float d_n_x = depth_image.at<float>(v, n_x_u);
        if (d_n_x < 0)
          continue;
        // on the boundary, not continous
        if (std::abs(d_n_x - d_p) > smooth_thre_ratio_ * d_p)
          continue;

        // neighbor y
        int n_y_v;
        if (v == height_) {
          n_y_v = v - 1;
          sign *= -1.0;
        } else {
          n_y_v = v + 1;
        }
        Point n_y;
        n_y << vertex_map.at<cv::Vec3f>(n_y_v, u)[0],
            vertex_map.at<cv::Vec3f>(n_y_v, u)[1],
            vertex_map.at<cv::Vec3f>(n_y_v, u)[2];

        float d_n_y = depth_image.at<float>(n_y_v, u);
        if (d_n_y < 0)
          continue;
        // on the boundary, not continous
        if (std::abs(d_n_y - d_p) > smooth_thre_ratio_ * d_p)
          continue;
        Point dx = n_x - p;
        Point dy = n_y - p;

        Point normal = (dx.cross(dy)).normalized() * sign;
        cv::Vec3f& normals = normal_image.at<cv::Vec3f>(v, u);
        for (int k = 0; k <= 2; k++)
          normals[k] = normal(k);
      }
    }
  }
  return normal_image;
}

Pointcloud NpTsdfServer::extractPointCloud(
    const cv::Mat& vertex_map, const cv::Mat& depth_image) const {
  Pointcloud points_C;
  for (int v = 0; v < vertex_map.rows; v++) {
    for (int u = 0; u < vertex_map.cols; u++) {
      cv::Vec3f vertex = vertex_map.at<cv::Vec3f>(v, u);
      if (depth_image.at<float>(v, u) > 0) {
        Point p_C(vertex[0], vertex[1], vertex[2]);
        points_C.push_back(p_C);
      }
    }
  }
  return points_C;
}

Colors NpTsdfServer::extractColors(
    const cv::Mat& color_image, const cv::Mat& depth_image) const {
  Colors colors;
  for (int v = 0; v < color_image.rows; v++) {
    for (int u = 0; u < color_image.cols; u++) {
      // BGR
      cv::Vec3b color = color_image.at<cv::Vec3b>(v, u);
      if (depth_image.at<float>(v, u) > 0) {
        // RGB
        Color c_C(color[2], color[1], color[0]);
        colors.push_back(c_C);
      }
    }
  }
  return colors;
}

Pointcloud NpTsdfServer::extractNormals(
    const cv::Mat& normal_image, const cv::Mat& depth_image) const {
  Pointcloud normals_C;
  for (int v = 0; v < normal_image.rows; v++) {
    for (int u = 0; u < normal_image.cols; u++) {
      cv::Vec3f vertex = normal_image.at<cv::Vec3f>(v, u);
      if (depth_image.at<float>(v, u) > 0) {
        Ray n_C(vertex[0], vertex[1], vertex[2]);
        normals_C.push_back(n_C);
      }
    }
  }
  return normals_C;
}

}  // namespace voxblox
