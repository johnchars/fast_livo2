/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include <vikit/camera_loader.h>
#include <boost/filesystem.hpp>
#include <chrono>
#include <cmath>
#include <sstream>
#include "LIVMapper.h"
#include "utils/frame_transforms.h"

namespace {
std::string FormatVector(const std::vector<double>& values) {
  std::ostringstream oss;
  oss << "[";
  for (size_t index = 0; index < values.size(); ++index) {
    if (index > 0)
      oss << ", ";
    oss << values[index];
  }
  oss << "]";
  return oss.str();
}

double ToMilliseconds(const std::chrono::steady_clock::duration& duration) {
  return std::chrono::duration<double, std::milli>(duration).count();
}
}  // namespace

// 每帧耗时统计日志：10 Hz 下每帧十余条，字符串格式化与输出本身就是可观开销。
// 统一由 debug.verbose_timing_en 控制，默认关闭，仅在定位性能问题时打开。
#define LIV_TIMING_LOG(...)        \
  do {                             \
    if (this->verbose_timing_en) { \
      RCLCPP_INFO(__VA_ARGS__);    \
    }                              \
  } while (0)

using namespace Sophus;
LIVMapper::LIVMapper(rclcpp::Node::SharedPtr& node, std::string node_name, const rclcpp::NodeOptions& options,
                     bool initialize_output)
    : node(node ? node : std::make_shared<rclcpp::Node>(node_name, options)), extT(0, 0, 0), extR(M3D::Identity()) {
  extrinT.assign(3, 0.0);
  extrinR.assign(9, 0.0);
  cameraextrinT.assign(3, 0.0);
  cameraextrinR.assign(9, 0.0);
  node = this->node;

  p_pre.reset(new Preprocess());
  p_imu.reset(new ImuProcess());

  readParameters(this->node);
  VoxelMapConfig voxel_config;
  loadVoxelConfig(this->node, voxel_config);

  visual_sub_map.reset(new PointCloudXYZI());
  feats_undistort.reset(new PointCloudXYZI());
  feats_down_body.reset(new PointCloudXYZI());
  feats_down_world.reset(new PointCloudXYZI());
  pcl_w_wait_pub.reset(new PointCloudXYZI());
  pcl_wait_pub.reset(new PointCloudXYZI());
  pcl_wait_save.reset(new PointCloudXYZRGB());
  pcl_wait_save_intensity.reset(new PointCloudXYZI());
  voxelmap_manager.reset(new VoxelMapManager(voxel_config));
  vio_manager.reset(new VIOManager());
  root_dir = ROOT_DIR;
  initializeComponents(this->node);
  if (initialize_output) initializeFiles();
  path.header.stamp = this->node->now();
  path.header.frame_id = world_frame_id;
}

LIVMapper::~LIVMapper() {}

void LIVMapper::readParameters(rclcpp::Node::SharedPtr& node) {
  // declare parameters
  auto try_declare = [node]<typename ParameterT>(const std::string& name, const ParameterT& default_value) {
    if (!node->has_parameter(name)) {
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.dynamic_typing = node->has_parameter("managed_mode") && node->get_parameter("managed_mode").as_bool();
      return node->declare_parameter<ParameterT>(name, default_value, descriptor);
    } else {
      return node->get_parameter(name).get_value<ParameterT>();
    }
  };

  // declare parameter
  try_declare.template operator()<std::string>("common.lid_topic", "/livox/lidar");
  try_declare.template operator()<std::string>("common.imu_topic", "/livox/imu");
  try_declare.template operator()<bool>("common.ros_driver_bug_fix", false);
  try_declare.template operator()<int>("common.img_en", 1);
  try_declare.template operator()<int>("common.lidar_en", 1);
  try_declare.template operator()<std::string>("common.img_topic", "/left_camera/image");
  try_declare.template operator()<bool>("common.enable_image_processing", false);

  try_declare.template operator()<bool>("vio.normal_en", true);
  try_declare.template operator()<bool>("vio.inverse_composition_en", false);
  try_declare.template operator()<int>("vio.max_iterations", 5);
  try_declare.template operator()<int>("vio.img_point_cov", 100);
  try_declare.template operator()<bool>("vio.raycast_en", false);
  try_declare.template operator()<bool>("vio.exposure_estimate_en", true);
  try_declare.template operator()<double>("vio.inv_expo_cov", 0.1);
  try_declare.template operator()<int>("vio.grid_size", 5);       // 图像分割格子的格子大小，单位为像素
  try_declare.template operator()<int>("vio.grid_n_height", 17);  // 图像分割后格子的行数, grid_size<10生效
  try_declare.template operator()<int>("vio.patch_pyrimid_level", 4);
  try_declare.template operator()<int>("vio.patch_size", 8);
  try_declare.template operator()<int>("vio.outlier_threshold", 100);
  try_declare.template operator()<double>("time_offset.exposure_time_init", 0.0);
  try_declare.template operator()<double>("time_offset.img_time_offset", 0.0);
  try_declare.template operator()<bool>("uav.imu_rate_odom", false);
  try_declare.template operator()<bool>("uav.gravity_align_en", false);

  try_declare.template operator()<std::string>("evo.seq_name", "01");
  try_declare.template operator()<bool>("evo.pose_output_en", false);
  try_declare.template operator()<double>("imu.gyr_cov", 1.0);
  try_declare.template operator()<double>("imu.acc_cov", 1.0);
  try_declare.template operator()<double>("imu.b_acc_cov", 0.0001);
  try_declare.template operator()<double>("imu.b_gyr_cov", 0.0001);
  try_declare.template operator()<int>("imu.imu_int_frame", 30);
  try_declare.template operator()<bool>("imu.imu_en", true);
  try_declare.template operator()<bool>("imu.gravity_est_en", true);
  try_declare.template operator()<bool>("imu.ba_bg_est_en", true);

  try_declare.template operator()<double>("preprocess.blind", 0.01);
  try_declare.template operator()<double>("preprocess.filter_size_surf", 0.5);
  try_declare.template operator()<int>("preprocess.lidar_type", AVIA);
  try_declare.template operator()<int>("preprocess.scan_line", 6);
  try_declare.template operator()<int>("preprocess.point_filter_num", 3);
  try_declare.template operator()<bool>("preprocess.feature_extract_enabled", false);

  try_declare.template operator()<int>("pcd_save.interval", -1);
  try_declare.template operator()<bool>("pcd_save.pcd_save_en", false);
  try_declare.template operator()<bool>("pcd_save.colmap_output_en", false);
  try_declare.template operator()<double>("pcd_save.filter_size_pcd", 0.5);
  try_declare.template operator()<double>("publish.pub_voxel_size", 0.0);
  try_declare.template operator()<vector<double>>("extrin_calib.extrinsic_T", vector<double> {});
  try_declare.template operator()<vector<double>>("extrin_calib.extrinsic_R", vector<double> {});
  try_declare.template operator()<vector<double>>("extrin_calib.Pcl", vector<double> {});
  try_declare.template operator()<vector<double>>("extrin_calib.Rcl", vector<double> {});
  // 坐标系命名只从配置读取，不在代码中硬编码。world/body 必填；
  // state/lidar/publish 留空时分别启用兼容模式或关闭相应的可选变换。
  try_declare.template operator()<std::string>("frames.world_frame_id", "");
  try_declare.template operator()<std::string>("frames.body_frame_id", "");
  try_declare.template operator()<std::string>("frames.state_frame_id", "");
  try_declare.template operator()<std::string>("frames.lidar_frame_id", "");
  try_declare.template operator()<std::string>("frames.publish_frame_id", "");
  try_declare.template operator()<double>("frames.publish_tf_lookup_timeout", 0.0);
  try_declare.template operator()<double>("frames.publish_tf_fallback_max_age", 0.02);
  try_declare.template operator()<double>("debug.plot_time", -10);
  try_declare.template operator()<int>("debug.frame_cnt", 6);
  try_declare.template operator()<bool>("debug.pub_tf_en", true);
  try_declare.template operator()<bool>("debug.verbose_timing_en", false);
  try_declare.template operator()<bool>("debug.dump_state_log_en", false);

  try_declare.template operator()<double>("publish.blind_rgb_points", 0.01);
  try_declare.template operator()<int>("publish.pub_scan_num", 1);
  try_declare.template operator()<bool>("publish.pub_effect_point_en", false);
  try_declare.template operator()<bool>("publish.dense_map_en", false);
  try_declare.template operator()<bool>("publish.pub_path_en", true);
  try_declare.template operator()<int>("publish.path_max_size", 2000);
  try_declare.template operator()<int>("publish.path_pub_interval", 1);

  // get parameter
  this->node->get_parameter("common.lid_topic", lid_topic);
  this->node->get_parameter("common.imu_topic", imu_topic);
  this->node->get_parameter("common.ros_driver_bug_fix", ros_driver_fix_en);
  this->node->get_parameter("common.img_en", img_en);
  this->node->get_parameter("common.lidar_en", lidar_en);
  this->node->get_parameter("common.img_topic", img_topic);                              // 是否订阅图像帧
  this->node->get_parameter("common.enable_image_processing", enable_image_processing);  // 是否订阅压缩后图像帧

  this->node->get_parameter("vio.normal_en", normal_en);
  this->node->get_parameter("vio.inverse_composition_en", inverse_composition_en);
  this->node->get_parameter("vio.max_iterations", max_iterations);
  this->node->get_parameter("vio.img_point_cov", IMG_POINT_COV);
  this->node->get_parameter("vio.raycast_en", raycast_en);
  this->node->get_parameter("vio.exposure_estimate_en", exposure_estimate_en);
  this->node->get_parameter("vio.inv_expo_cov", inv_expo_cov);
  this->node->get_parameter("vio.grid_size", grid_size);
  this->node->get_parameter("vio.grid_n_height", grid_n_height);
  this->node->get_parameter("vio.patch_pyrimid_level", patch_pyrimid_level);
  this->node->get_parameter("vio.patch_size", patch_size);
  this->node->get_parameter("vio.outlier_threshold", outlier_threshold);
  this->node->get_parameter("time_offset.exposure_time_init", exposure_time_init);  // 相机曝光时间
  this->node->get_parameter("time_offset.img_time_offset", img_time_offset);        // 图像时间偏差
  this->node->get_parameter("time_offset.imu_time_offset", imu_time_offset);        // IMU时间偏差
  this->node->get_parameter("time_offset.lidar_time_offset", lidar_time_offset);    // 雷达时间偏差
  this->node->get_parameter("uav.imu_rate_odom", imu_prop_enable);
  this->node->get_parameter("uav.gravity_align_en", gravity_align_en);

  this->node->get_parameter("evo.seq_name", seq_name);
  this->node->get_parameter("evo.pose_output_en", pose_output_en);
  this->node->get_parameter("imu.gyr_cov", gyr_cov);
  this->node->get_parameter("imu.acc_cov", acc_cov);
  this->node->get_parameter("imu.b_acc_cov", b_acc_cov);
  this->node->get_parameter("imu.b_gyr_cov", b_gyr_cov);
  this->node->get_parameter("imu.imu_int_frame", imu_int_frame);
  this->node->get_parameter("imu.imu_en", imu_en);
  this->node->get_parameter("imu.gravity_est_en", gravity_est_en);
  this->node->get_parameter("imu.ba_bg_est_en", ba_bg_est_en);

  this->node->get_parameter("preprocess.blind", p_pre->blind);
  p_pre->blind_sqr = p_pre->blind * p_pre->blind;
  RCLCPP_INFO(this->node->get_logger(), "Set preprocess blind to %.12g", p_pre->blind);
  this->node->get_parameter("preprocess.filter_size_surf", filter_size_surf_min);
  this->node->get_parameter("preprocess.lidar_type", p_pre->lidar_type);
  this->node->get_parameter("preprocess.scan_line", p_pre->N_SCANS);
  this->node->get_parameter("preprocess.point_filter_num", p_pre->point_filter_num);
  this->node->get_parameter("preprocess.feature_extract_enabled", p_pre->feature_enabled);

  this->node->get_parameter("pcd_save.interval", pcd_save_interval);
  this->node->get_parameter("pcd_save.pcd_save_en", pcd_save_en);
  this->node->get_parameter("pcd_save.colmap_output_en", colmap_output_en);
  this->node->get_parameter("pcd_save.filter_size_pcd", filter_size_pcd);
  this->node->get_parameter("publish.pub_voxel_size", pub_voxel_size);
  this->node->get_parameter("extrin_calib.extrinsic_T", extrinT);  // 雷达到IMU的平移，R是旋转
  this->node->get_parameter("extrin_calib.extrinsic_R", extrinR);
  this->node->get_parameter("extrin_calib.Pcl", cameraextrinT);  // Pcl是相机到雷达的平移，Rcl是相机到雷达的旋转
  this->node->get_parameter("extrin_calib.Rcl", cameraextrinR);
  this->node->get_parameter("frames.world_frame_id", world_frame_id);
  this->node->get_parameter("frames.body_frame_id", body_frame_id);
  this->node->get_parameter("frames.state_frame_id", state_frame_id);
  this->node->get_parameter("frames.lidar_frame_id", lidar_frame_id);
  this->node->get_parameter("frames.publish_frame_id", publish_frame_id);
  this->node->get_parameter("frames.publish_tf_lookup_timeout", publish_tf_lookup_timeout);
  this->node->get_parameter("frames.publish_tf_fallback_max_age", publish_tf_fallback_max_age);
  // 坐标系名必须由配置提供。缺失时直接抛出，而不是回落到某个内置名字，
  // 否则 TF 树会静默挂到一个谁都不知道的 frame 上。
  if (world_frame_id.empty() || body_frame_id.empty()) {
    throw std::runtime_error("frames.world_frame_id and frames.body_frame_id must be set in the config file "
                             "(no built-in default); got world_frame_id='" +
                             world_frame_id + "', body_frame_id='" + body_frame_id + "'");
  }
  if (world_frame_id == body_frame_id) {
    throw std::runtime_error("frames.world_frame_id and frames.body_frame_id must differ; both are '" +
                             world_frame_id + "'");
  }
  if (state_frame_id == world_frame_id) {
    throw std::runtime_error("frames.state_frame_id must differ from frames.world_frame_id; both are '"
                             + world_frame_id + "'");
  }
  if (publish_frame_id == world_frame_id) {
    throw std::runtime_error("frames.publish_frame_id must differ from frames.world_frame_id; both are '"
                             + world_frame_id + "'");
  }
  if (state_frame_id.empty()) {
    RCLCPP_WARN(this->node->get_logger(),
                "frames.state_frame_id is empty; using legacy behavior that treats the IMU state as '%s'. "
                "Set state_frame_id and lidar_frame_id for a physically correct body pose.",
                body_frame_id.c_str());
  }
  if (publish_tf_lookup_timeout < 0.0 || publish_tf_fallback_max_age < 0.0) {
    throw std::runtime_error("frames.publish_tf_lookup_timeout and frames.publish_tf_fallback_max_age "
                             "must be non-negative");
  }
  this->node->get_parameter("debug.plot_time", plot_time);
  this->node->get_parameter("debug.frame_cnt", frame_cnt);
  this->node->get_parameter("debug.pub_tf_en", pub_tf_en);
  this->node->get_parameter("debug.verbose_timing_en", verbose_timing_en);
  this->node->get_parameter("debug.dump_state_log_en", dump_state_log_en);

  this->node->get_parameter("publish.blind_rgb_points", blind_rgb_points);
  this->node->get_parameter("publish.pub_scan_num", pub_scan_num);
  this->node->get_parameter("publish.pub_effect_point_en", pub_effect_point_en);
  this->node->get_parameter("publish.dense_map_en", dense_map_en);
  this->node->get_parameter("publish.pub_path_en", pub_path_en);
  this->node->get_parameter("publish.path_max_size", path_max_size);
  this->node->get_parameter("publish.path_pub_interval", path_pub_interval);
  if (path_pub_interval < 1)
    path_pub_interval = 1;
  // 需在 debug.verbose_timing_en 读取之后再下发给 Preprocess
  p_pre->verbose_timing_en = verbose_timing_en;

  logLoadedParameters();
}

void LIVMapper::logLoadedParameters() const {
  auto logger = this->node->get_logger();

  RCLCPP_INFO(logger, "Loaded parameters:");
  RCLCPP_INFO(logger, "  [common]");
  RCLCPP_INFO(logger, "    common.lid_topic: %s", lid_topic.c_str());
  RCLCPP_INFO(logger, "    common.imu_topic: %s", imu_topic.c_str());
  RCLCPP_INFO(logger, "    common.ros_driver_bug_fix: %s", ros_driver_fix_en ? "true" : "false");
  RCLCPP_INFO(logger, "    common.img_en: %d", img_en);
  RCLCPP_INFO(logger, "    common.lidar_en: %d", lidar_en);
  RCLCPP_INFO(logger, "    common.img_topic: %s", img_topic.c_str());
  RCLCPP_INFO(logger, "    common.enable_image_processing: %s", enable_image_processing ? "true" : "false");

  RCLCPP_INFO(logger, "  [vio]");
  RCLCPP_INFO(logger, "    vio.normal_en: %s", normal_en ? "true" : "false");
  RCLCPP_INFO(logger, "    vio.inverse_composition_en: %s", inverse_composition_en ? "true" : "false");
  RCLCPP_INFO(logger, "    vio.max_iterations: %d", max_iterations);
  RCLCPP_INFO(logger, "    vio.img_point_cov: %d", IMG_POINT_COV);
  RCLCPP_INFO(logger, "    vio.raycast_en: %s", raycast_en ? "true" : "false");
  RCLCPP_INFO(logger, "    vio.exposure_estimate_en: %s", exposure_estimate_en ? "true" : "false");
  RCLCPP_INFO(logger, "    vio.inv_expo_cov: %.12g", inv_expo_cov);
  RCLCPP_INFO(logger, "    vio.grid_size: %d", grid_size);
  RCLCPP_INFO(logger, "    vio.grid_n_height: %d", grid_n_height);
  RCLCPP_INFO(logger, "    vio.patch_pyrimid_level: %d", patch_pyrimid_level);
  RCLCPP_INFO(logger, "    vio.patch_size: %d", patch_size);
  RCLCPP_INFO(logger, "    vio.outlier_threshold: %d", outlier_threshold);

  RCLCPP_INFO(logger, "  [time_offset]");
  RCLCPP_INFO(logger, "    time_offset.exposure_time_init: %.12g", exposure_time_init);
  RCLCPP_INFO(logger, "    time_offset.img_time_offset: %.12g", img_time_offset);
  RCLCPP_INFO(logger, "    time_offset.imu_time_offset: %.12g", imu_time_offset);
  RCLCPP_INFO(logger, "    time_offset.lidar_time_offset: %.12g", lidar_time_offset);

  RCLCPP_INFO(logger, "  [uav]");
  RCLCPP_INFO(logger, "    uav.imu_rate_odom: %s", imu_prop_enable ? "true" : "false");
  RCLCPP_INFO(logger, "    uav.gravity_align_en: %s", gravity_align_en ? "true" : "false");

  RCLCPP_INFO(logger, "  [evo]");
  RCLCPP_INFO(logger, "    evo.seq_name: %s", seq_name.c_str());
  RCLCPP_INFO(logger, "    evo.pose_output_en: %s", pose_output_en ? "true" : "false");

  RCLCPP_INFO(logger, "  [imu]");
  RCLCPP_INFO(logger, "    imu.gyr_cov: %.12g", gyr_cov);
  RCLCPP_INFO(logger, "    imu.acc_cov: %.12g", acc_cov);
  RCLCPP_INFO(logger, "    imu.b_acc_cov: %.12g", b_acc_cov);
  RCLCPP_INFO(logger, "    imu.b_gyr_cov: %.12g", b_gyr_cov);
  RCLCPP_INFO(logger, "    imu.imu_int_frame: %d", imu_int_frame);
  RCLCPP_INFO(logger, "    imu.imu_en: %s", imu_en ? "true" : "false");
  RCLCPP_INFO(logger, "    imu.gravity_est_en: %s", gravity_est_en ? "true" : "false");
  RCLCPP_INFO(logger, "    imu.ba_bg_est_en: %s", ba_bg_est_en ? "true" : "false");

  RCLCPP_INFO(logger, "  [preprocess]");
  RCLCPP_INFO(logger, "    preprocess.blind: %.12g", p_pre->blind);
  RCLCPP_INFO(logger, "    preprocess.filter_size_surf: %.12g", filter_size_surf_min);
  RCLCPP_INFO(logger, "    preprocess.lidar_type: %d", p_pre->lidar_type);
  RCLCPP_INFO(logger, "    preprocess.scan_line: %d", p_pre->N_SCANS);
  RCLCPP_INFO(logger, "    preprocess.point_filter_num: %d", p_pre->point_filter_num);
  RCLCPP_INFO(logger, "    preprocess.feature_extract_enabled: %s", p_pre->feature_enabled ? "true" : "false");

  RCLCPP_INFO(logger, "  [pcd_save]");
  RCLCPP_INFO(logger, "    pcd_save.interval: %d", pcd_save_interval);
  RCLCPP_INFO(logger, "    pcd_save.pcd_save_en: %s", pcd_save_en ? "true" : "false");
  RCLCPP_INFO(logger, "    pcd_save.colmap_output_en: %s", colmap_output_en ? "true" : "false");
  RCLCPP_INFO(logger, "    pcd_save.filter_size_pcd: %.12g", filter_size_pcd);

  RCLCPP_INFO(logger, "  [extrin_calib]");
  RCLCPP_INFO(logger, "    extrin_calib.extrinsic_T: %s", FormatVector(extrinT).c_str());
  RCLCPP_INFO(logger, "    extrin_calib.extrinsic_R: %s", FormatVector(extrinR).c_str());
  RCLCPP_INFO(logger, "    extrin_calib.Pcl: %s", FormatVector(cameraextrinT).c_str());
  RCLCPP_INFO(logger, "    extrin_calib.Rcl: %s", FormatVector(cameraextrinR).c_str());

  RCLCPP_INFO(logger, "  [frames]");
  RCLCPP_INFO(logger, "    frames.world_frame_id: %s", world_frame_id.c_str());
  RCLCPP_INFO(logger, "    frames.body_frame_id: %s", body_frame_id.c_str());
  RCLCPP_INFO(logger, "    frames.state_frame_id: %s",
              state_frame_id.empty() ? "<legacy: body_frame_id>" : state_frame_id.c_str());
  RCLCPP_INFO(logger, "    frames.lidar_frame_id: %s",
              lidar_frame_id.empty() ? "<not configured>" : lidar_frame_id.c_str());
  RCLCPP_INFO(logger, "    frames.publish_frame_id: %s",
              publish_frame_id.empty() ? "<disabled>" : publish_frame_id.c_str());
  RCLCPP_INFO(logger, "    frames.publish_tf_lookup_timeout: %.12g", publish_tf_lookup_timeout);
  RCLCPP_INFO(logger, "    frames.publish_tf_fallback_max_age: %.12g", publish_tf_fallback_max_age);

  RCLCPP_INFO(logger, "  [debug]");
  RCLCPP_INFO(logger, "    debug.plot_time: %.12g", plot_time);
  RCLCPP_INFO(logger, "    debug.frame_cnt: %d", frame_cnt);
  RCLCPP_INFO(logger, "    debug.pub_tf_en: %s", pub_tf_en ? "true" : "false");
  RCLCPP_INFO(logger, "    debug.verbose_timing_en: %s", verbose_timing_en ? "true" : "false");
  RCLCPP_INFO(logger, "    debug.dump_state_log_en: %s", dump_state_log_en ? "true" : "false");

  RCLCPP_INFO(logger, "  [publish]");
  RCLCPP_INFO(logger, "    publish.blind_rgb_points: %.12g", blind_rgb_points);
  RCLCPP_INFO(logger, "    publish.pub_scan_num: %d", pub_scan_num);
  RCLCPP_INFO(logger, "    publish.pub_effect_point_en: %s", pub_effect_point_en ? "true" : "false");
  RCLCPP_INFO(logger, "    publish.dense_map_en: %s", dense_map_en ? "true" : "false");
  RCLCPP_INFO(logger, "    publish.pub_path_en: %s", pub_path_en ? "true" : "false");
  RCLCPP_INFO(logger, "    publish.path_max_size: %d", path_max_size);
  RCLCPP_INFO(logger, "    publish.path_pub_interval: %d", path_pub_interval);
}

void LIVMapper::initializeComponents(rclcpp::Node::SharedPtr& node) {
  if (extrinT.size() != 3 || extrinR.size() != 9 || cameraextrinT.size() != 3 || cameraextrinR.size() != 9) {
    throw std::runtime_error("Extrinsic translations must have 3 values and rotations 9 values");
  }
  downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);

  // extrinT.assign({0.04165, 0.02326, -0.0284});
  // extrinR.assign({1, 0, 0, 0, 1, 0, 0, 0, 1});
  // cameraextrinT.assign({0.0194384, 0.104689,-0.0251952});
  // cameraextrinR.assign({0.00610193,-0.999863,-0.0154172,-0.00615449,0.0153796,-0.999863,0.999962,0.00619598,-0.0060598});

  extT << VEC_FROM_ARRAY(extrinT);
  extR << MAT_FROM_ARRAY(extrinR);
  body_to_state_transform.setIdentity();
  if (!state_frame_id.empty() && state_frame_id == lidar_frame_id
      && (!extT.isZero(1e-9) || !extR.isApprox(M3D::Identity(), 1e-9))) {
    throw std::runtime_error("frames.state_frame_id and frames.lidar_frame_id cannot name the same frame when "
                             "extrin_calib.extrinsic_R/T is non-identity");
  }

  voxelmap_manager->extT_ << VEC_FROM_ARRAY(extrinT);
  voxelmap_manager->extR_ << MAT_FROM_ARRAY(extrinR);
  voxelmap_manager->world_frame_id_ = world_frame_id;

  if (node->has_parameter("managed_mode") && node->get_parameter("managed_mode").as_bool()) {
    // vikit declares optional camera values on demand. Declare them as
    // reloadable too so an omitted key does not retain another profile's value.
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    for (const auto* key : {"camera.d0", "camera.d1", "camera.d2", "camera.d3", "camera.scale"}) {
      if (!node->has_parameter(key))
        node->declare_parameter<double>(key, std::string(key) == "camera.scale" ? 1.0 : 0.0, descriptor, true);
    }
    if (!node->has_parameter("camera.calib_file"))
      node->declare_parameter<std::string>("camera.calib_file", "", descriptor, true);
  }

  if (!vk::camera_loader::loadFromRosNs(this->node, "camera", vio_manager->cam))
    throw std::runtime_error("Camera model not correctly specified.");

  vio_manager->grid_size = grid_size;
  vio_manager->patch_size = patch_size;
  vio_manager->outlier_threshold = outlier_threshold;
  vio_manager->setImuToLidarExtrinsic(extT, extR);
  vio_manager->setLidarToCameraExtrinsic(cameraextrinR, cameraextrinT);
  vio_manager->state = &_state;
  vio_manager->state_propagat = &state_propagat;
  vio_manager->max_iterations = max_iterations;
  vio_manager->img_point_cov = IMG_POINT_COV;
  vio_manager->normal_en = normal_en;
  vio_manager->inverse_composition_en = inverse_composition_en;
  vio_manager->raycast_en = raycast_en;
  vio_manager->grid_n_width = grid_n_width;
  vio_manager->grid_n_height = grid_n_height;
  vio_manager->patch_pyrimid_level = patch_pyrimid_level;
  vio_manager->exposure_estimate_en = exposure_estimate_en;
  vio_manager->colmap_output_en = colmap_output_en;
  vio_manager->initializeVIO();

  p_imu->set_extrinsic(extT, extR);
  p_imu->set_gyr_cov_scale(V3D(gyr_cov, gyr_cov, gyr_cov));
  p_imu->set_acc_cov_scale(V3D(acc_cov, acc_cov, acc_cov));
  p_imu->set_inv_expo_cov(inv_expo_cov);
  p_imu->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
  p_imu->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));
  p_imu->set_imu_init_frame_num(imu_int_frame);

  if (!imu_en)
    p_imu->disable_imu();
  if (!gravity_est_en)
    p_imu->disable_gravity_est();
  if (!ba_bg_est_en)
    p_imu->disable_bias_est();
  if (!exposure_estimate_en)
    p_imu->disable_exposure_est();

  slam_mode_ = (img_en && lidar_en) ? LIVO : imu_en ? ONLY_LIO : ONLY_LO;
}

void LIVMapper::initializeFiles() {
  namespace fs = boost::filesystem;
  // Define target directories for Colmap outputs and point clouds
  std::vector<std::string> target_dirs = {std::string(ROOT_DIR) + "Log/Colmap/images",
                                          std::string(ROOT_DIR) + "Log/Colmap/sparse/0",
                                          std::string(ROOT_DIR) + "Log/PCD"};

  // Conditionally clear and recreate directories when both flags are enabled
  if (pcd_save_en && colmap_output_en) {
    for (const auto& dir_path : target_dirs) {
      fs::path dir(dir_path);
      // Remove existing directory and all contents
      if (fs::exists(dir)) {
        try {
          uintmax_t removed_count = fs::remove_all(dir);
          std::cout << "Removed " << removed_count << " items from " << dir_path << std::endl;
        } catch (const fs::filesystem_error& e) {
          // Handle potential permission errors during deletion
          std::cerr << "Failed to remove " << dir_path << ": " << e.what() << std::endl;
          continue;
        }
      }

      // Recreate the directory structure
      try {
        if (fs::create_directories(dir)) {
          std::cout << "Created directory: " << dir_path << std::endl;
        }
      } catch (const fs::filesystem_error& e) {
        // Handle directory creation failures (e.g., permission issues)
        std::cerr << "Failed to create " << dir_path << ": " << e.what() << std::endl;
      }
    }
  }

  // Ensure all target directories exist regardless of flags
  for (const auto& dir_path : target_dirs) {
    fs::path dir(dir_path);
    if (!fs::exists(dir)) {
      try {
        if (fs::create_directories(dir)) {
          std::cout << "Created directory: " << dir_path << std::endl;
        }
      } catch (const fs::filesystem_error& e) {
        // Note: This may fail if parent directories lack write permissions
        std::cerr << "Failed to create " << dir_path << ": " << e.what() << std::endl;
      }
    }
  }
  vio_manager->initializeOutputFiles();
  if (colmap_output_en)
    fout_points.open(std::string(ROOT_DIR) + "Log/Colmap/sparse/0/points3D.txt", std::ios::out);
  if (pcd_save_interval > 0)
    fout_pcd_pos.open(std::string(ROOT_DIR) + "Log/PCD/scans_pos.json", std::ios::out);
  // mat_pre.txt / mat_out.txt 为逐帧状态调试日志，每帧写入并 std::endl 强制刷盘，
  // 在 eMMC/SD 卡等慢速存储上代价明显，默认不开启。
  if (dump_state_log_en) {
    fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"), std::ios::out);
    fout_out.open(DEBUG_FILE_DIR("mat_out.txt"), std::ios::out);
  }
}

void LIVMapper::initializeSubscribersAndPublishers(rclcpp::Node::SharedPtr& node,
                                                   image_transport::ImageTransport& it_) {
  image_transport::ImageTransport it(this->node);
  if (p_pre->lidar_type == AVIA) {
    sub_pcl = this->node->create_subscription<livox_ros_driver2::msg::CustomMsg>(
        lid_topic, 20000, std::bind(&LIVMapper::livox_pcl_cbk, this, std::placeholders::_1));
  } else {
    sub_pcl = this->node->create_subscription<sensor_msgs::msg::PointCloud2>(
        lid_topic, 20000, std::bind(&LIVMapper::standard_pcl_cbk, this, std::placeholders::_1));
  }
  sub_imu = this->node->create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, 20000, std::bind(&LIVMapper::imu_cbk, this, std::placeholders::_1));
  if (img_en && enable_image_processing) {
    sub_img_compressed = this->node->create_subscription<sensor_msgs::msg::CompressedImage>(
        img_topic, 20000, std::bind(&LIVMapper::jpeg_callback, this, std::placeholders::_1));
  } else if (img_en) {
    sub_img = this->node->create_subscription<sensor_msgs::msg::Image>(
        img_topic, 20000, std::bind(&LIVMapper::img_cbk, this, std::placeholders::_1));
  }
  pubLaserCloudFullRes =
      this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", 100);  // 点云地图发布器
  pubLaserCloudIntensity =
      this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered_intensity", 100);
  pubLaserCloudRGB = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered_rgb", 100);
  pubNormal = this->node->create_publisher<visualization_msgs::msg::MarkerArray>("/visualization_marker", 100);
  pubSubVisualMap = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_visual_sub_map_before", 100);
  pubLaserCloudEffect = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_effected", 100);
  // pubLaserCloudMap = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/Laser_map", 100);
  pubOdomAftMapped = this->node->create_publisher<nav_msgs::msg::Odometry>("/aft_mapped_to_init", 10);
  pubPath = this->node->create_publisher<nav_msgs::msg::Path>("/path", 10);
  plane_pub = this->node->create_publisher<visualization_msgs::msg::Marker>("/planner_normal", 1);
  voxel_pub = this->node->create_publisher<visualization_msgs::msg::MarkerArray>("/voxels", 1);
  // pubLaserCloudDyn = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/dyn_obj", 100); // 实际未起作用
  // pubLaserCloudDynRmed = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/dyn_obj_removed", 100);
  // pubLaserCloudDynDbg = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/dyn_obj_dbg_hist", 100);
  mavros_pose_publisher = this->node->create_publisher<geometry_msgs::msg::PoseStamped>("/mavros/vision_pose/pose", 10);
  // 只有状态原点或发布 frame 需要换算时才监听 TF；旧配置的兼容模式不引入额外 DDS 订阅。
  const bool needs_tf = !state_frame_id.empty() || (!publish_frame_id.empty() && publish_frame_id != body_frame_id);
  if (needs_tf) {
    tf_buffer = std::make_shared<tf2_ros::Buffer>(this->node->get_clock());
    tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, this->node, true);
  }
  if (pub_tf_en) {
    tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(this->node);
  }
  pubImage = it.advertise("/rgb_img", 1);
  pubImuPropOdom = this->node->create_publisher<nav_msgs::msg::Odometry>("/LIVO2/imu_propagate", 10000);
  imu_prop_timer = this->node->create_wall_timer(0.004s, std::bind(&LIVMapper::imu_prop_callback, this));
  voxelmap_manager->voxel_map_pub_ =
      this->node->create_publisher<visualization_msgs::msg::MarkerArray>("/planes", 10000);
}

void LIVMapper::jpeg_callback(const sensor_msgs::msg::CompressedImage::SharedPtr msg) {
  // Skip processing if image processing is globally disabled
  if (!img_en)
    return;
  if (!enable_image_processing) {
    RCLCPP_DEBUG(node->get_logger(), "Image processing disabled in config");
    return;
  }
  static auto last_jpeg_cbk_time = std::chrono::time_point<std::chrono::steady_clock> {};
  auto jpeg_cbk_now = std::chrono::steady_clock::now();
  double interval_ms = .0;
  double decode_ms = .0;
  if (last_jpeg_cbk_time != std::chrono::time_point<std::chrono::steady_clock> {}) {
    interval_ms = std::chrono::duration<double, std::milli>(jpeg_cbk_now - last_jpeg_cbk_time).count();
  }
  last_jpeg_cbk_time = jpeg_cbk_now;
  try {
    // Decode JPEG image
    auto t_decode = std::chrono::steady_clock::now();
    cv::Mat image = cv::imdecode(cv::Mat(msg->data), cv::IMREAD_COLOR);
    decode_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_decode).count();
    if (image.empty()) {
      RCLCPP_ERROR(node->get_logger(), "Failed to decode JPEG image");
      return;
    }
    // Calculate adjusted timestamp
    double msg_header_time = stamp2Sec(msg->header.stamp) + img_time_offset;
    // Skip duplicate or out-of-order images
    if (abs(msg_header_time - last_timestamp_img) < 0.001)
      return;
    if (msg_header_time < last_timestamp_img) {
      RCLCPP_ERROR(node->get_logger(), "image loop back.");
      return;
    }
    // Skip images arriving too fast
    if (msg_header_time - last_timestamp_img < 0.02) {
      RCLCPP_WARN(node->get_logger(), "Image need Jumps: %.6f", msg_header_time);
      return;
    }
    // Add to processing buffers
    mtx_buffer.lock();
    img_buffer.push_back(image);
    img_time_buffer.push_back(msg_header_time);
    last_timestamp_img = msg_header_time;
    mtx_buffer.unlock();
    // Notify processing thread
    sig_buffer.notify_all();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node->get_logger(), "Error decoding JPEG: %s", e.what());
  }
  if (interval_ms > 10.0 && decode_ms > 10.0) {
    RCLCPP_WARN(node->get_logger(), "JPEG callback interval: %.2f ms, decode time: %.2f ms", interval_ms, decode_ms);
  }
}

void LIVMapper::handleFirstFrame() {
  if (!is_first_frame) {
    _first_lidar_time = LidarMeasures.last_lio_update_time;
    p_imu->first_lidar_time = _first_lidar_time;  // Only for IMU data log
    is_first_frame = true;
    cout << "FIRST LIDAR FRAME!" << endl;
  }
}

void LIVMapper::gravityAlignment() {
  if (!p_imu->imu_need_init && !gravity_align_finished) {
    std::cout << "Gravity Alignment Starts" << std::endl;
    V3D ez(0, 0, -1), gz(_state.gravity);
    Eigen::Quaterniond G_q_I0 = Eigen::Quaterniond::FromTwoVectors(gz, ez);
    M3D G_R_I0 = G_q_I0.toRotationMatrix();

    _state.pos_end = G_R_I0 * _state.pos_end;
    _state.rot_end = G_R_I0 * _state.rot_end;
    _state.vel_end = G_R_I0 * _state.vel_end;
    _state.gravity = G_R_I0 * _state.gravity;
    gravity_align_finished = true;
    std::cout << "Gravity Alignment Finished" << std::endl;
  }
}

void LIVMapper::processImu() {
  // double t0 = omp_get_wtime();

  p_imu->Process2(LidarMeasures, _state, feats_undistort);

  if (gravity_align_en)
    gravityAlignment();

  state_propagat = _state;
  voxelmap_manager->state_ = _state;
  voxelmap_manager->feats_undistort_ = feats_undistort;

  // double t_prop = omp_get_wtime();

  // std::cout << "[ Mapping ] feats_undistort: " << feats_undistort->size() << std::endl;
  // std::cout << "[ Mapping ] predict cov: " << _state.cov.diagonal().transpose() << std::endl;
  // std::cout << "[ Mapping ] predict sta: " << state_propagat.pos_end.transpose() <<
  // state_propagat.vel_end.transpose() << std::endl;
}

void LIVMapper::stateEstimationAndMapping() {
  auto stage_begin = std::chrono::steady_clock::now();
  switch (LidarMeasures.lio_vio_flg) {
    case VIO:
      handleVIO();
      LIV_TIMING_LOG(this->node->get_logger(), "[stateEstimationAndMapping] mode=VIO total: %.3f ms",
                  ToMilliseconds(std::chrono::steady_clock::now() - stage_begin));
      break;
    case LIO:
    case LO:
      handleLIO();
      LIV_TIMING_LOG(this->node->get_logger(), "[stateEstimationAndMapping] mode=%s total: %.3f ms",
                  LidarMeasures.lio_vio_flg == LIO ? "LIO" : "LO",
                  ToMilliseconds(std::chrono::steady_clock::now() - stage_begin));
      break;
  }
}

void LIVMapper::handleVIO() {
  euler_cur = RotMtoEuler(_state.rot_end);
  if (dump_state_log_en) {
    fout_pre << std::setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " "
             << euler_cur.transpose() * 57.3 << " " << _state.pos_end.transpose() << " " << _state.vel_end.transpose()
             << " " << _state.bias_g.transpose() << " " << _state.bias_a.transpose() << " "
             << V3D(_state.inv_expo_time, 0, 0).transpose() << std::endl;
  }

  if (pcl_w_wait_pub->empty() || (pcl_w_wait_pub == nullptr)) {
    std::cout << "[ VIO ] No point!!!" << std::endl;
    return;
  }

  // std::cout << "[ VIO ] Raw feature num: " << pcl_w_wait_pub->points.size() << std::endl;

  if (fabs((LidarMeasures.last_lio_update_time - _first_lidar_time) - plot_time) < (frame_cnt / 2 * 0.1)) {
    vio_manager->plot_flag = true;
  } else {
    vio_manager->plot_flag = false;
  }

  vio_manager->processFrame(LidarMeasures.measures.back().img, _pv_list, voxelmap_manager->voxel_map_,
                            LidarMeasures.last_lio_update_time - _first_lidar_time);

  if (imu_prop_enable) {
    ekf_finish_once = true;
    latest_ekf_state = _state;
    latest_ekf_time = LidarMeasures.last_lio_update_time;
    state_update_flg = true;
  }

  // int size_sub_map = vio_manager->visual_sub_map_cur.size();
  // visual_sub_map->reserve(size_sub_map);
  // for (int i = 0; i < size_sub_map; i++)
  // {
  //   PointType temp_map;
  //   temp_map.x = vio_manager->visual_sub_map_cur[i]->pos_[0];
  //   temp_map.y = vio_manager->visual_sub_map_cur[i]->pos_[1];
  //   temp_map.z = vio_manager->visual_sub_map_cur[i]->pos_[2];
  //   temp_map.intensity = 0.;
  //   visual_sub_map->push_back(temp_map);
  // }

  publish_frame_world(pubLaserCloudFullRes, pubLaserCloudIntensity, pubLaserCloudRGB, vio_manager);
  publish_img_rgb(pubImage, vio_manager);

  euler_cur = RotMtoEuler(_state.rot_end);
  if (dump_state_log_en) {
    fout_out << std::setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " "
             << euler_cur.transpose() * 57.3 << " " << _state.pos_end.transpose() << " " << _state.vel_end.transpose()
             << " " << _state.bias_g.transpose() << " " << _state.bias_a.transpose() << " "
             << V3D(_state.inv_expo_time, 0, 0).transpose() << " " << feats_undistort->points.size() << std::endl;
  }
}

void LIVMapper::handleLIO() {
  auto handle_lio_begin = std::chrono::steady_clock::now();
  euler_cur = RotMtoEuler(_state.rot_end);
  if (dump_state_log_en) {
    fout_pre << setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " "
             << euler_cur.transpose() * 57.3 << " " << _state.pos_end.transpose() << " " << _state.vel_end.transpose()
             << " " << _state.bias_g.transpose() << " " << _state.bias_a.transpose() << " "
             << V3D(_state.inv_expo_time, 0, 0).transpose() << endl;
  }

  if (feats_undistort->empty() || (feats_undistort == nullptr)) {
    std::cout << "[ LIO ]: No point!!!" << std::endl;
    return;
  }

  double t0 = omp_get_wtime();

  auto downsample_begin = std::chrono::steady_clock::now();
  downSizeFilterSurf.setInputCloud(feats_undistort);
  downSizeFilterSurf.filter(*feats_down_body);
  auto downsample_end = std::chrono::steady_clock::now();

  double t_down = omp_get_wtime();

  feats_down_size = feats_down_body->points.size();
  voxelmap_manager->feats_down_body_ = feats_down_body;
  auto transform_begin = std::chrono::steady_clock::now();
  transformLidar(_state.rot_end, _state.pos_end, feats_down_body, feats_down_world);
  auto transform_end = std::chrono::steady_clock::now();
  voxelmap_manager->feats_down_world_ = feats_down_world;
  voxelmap_manager->feats_down_size_ = feats_down_size;

  if (!lidar_map_inited) {
    lidar_map_inited = true;
    auto build_map_begin = std::chrono::steady_clock::now();
    voxelmap_manager->BuildVoxelMap();
    auto build_map_end = std::chrono::steady_clock::now();
    LIV_TIMING_LOG(this->node->get_logger(), "[handleLIO] BuildVoxelMap: %.3f ms",
                ToMilliseconds(build_map_end - build_map_begin));
  }

  double t1 = omp_get_wtime();

  auto state_estimation_begin = std::chrono::steady_clock::now();
  voxelmap_manager->StateEstimation(state_propagat);
  auto state_estimation_end = std::chrono::steady_clock::now();
  _state = voxelmap_manager->state_;
  _pv_list = voxelmap_manager->pv_list_;

  double t2 = omp_get_wtime();

  if (imu_prop_enable) {
    ekf_finish_once = true;
    latest_ekf_state = _state;
    latest_ekf_time = LidarMeasures.last_lio_update_time;
    state_update_flg = true;
  }

  if (pose_output_en) {
    std::ofstream outFile, evoFile;
    if (!pos_opend) {
      evoFile.open(std::string(ROOT_DIR) + "Log/result/" + seq_name + ".txt", std::ios::out);
      pos_opend = true;
      if (!evoFile.is_open())
        RCLCPP_ERROR(this->node->get_logger(), "open fail\n");
    } else {
      evoFile.open(std::string(ROOT_DIR) + "Log/result/" + seq_name + ".txt", std::ios::app);
      if (!evoFile.is_open())
        RCLCPP_ERROR(this->node->get_logger(), "open fail\n");
    }
    tf2::Transform world_to_body;
    if (computeBodyTransform(worldToStateTransform(_state), world_to_body)) {
      const tf2::Quaternion q = world_to_body.getRotation();
      evoFile << std::fixed << LidarMeasures.last_lio_update_time << " " << world_to_body.getOrigin().x() << " "
              << world_to_body.getOrigin().y() << " " << world_to_body.getOrigin().z() << " " << q.x() << " "
              << q.y() << " " << q.z() << " " << q.w() << std::endl;
    }
  }

  euler_cur = RotMtoEuler(_state.rot_end);
  auto publish_odom_begin = std::chrono::steady_clock::now();
  publish_odometry(pubOdomAftMapped);
  auto publish_odom_end = std::chrono::steady_clock::now();

  double t3 = omp_get_wtime();

  auto world_lidar_begin = std::chrono::steady_clock::now();
  PointCloudXYZI::Ptr world_lidar(new PointCloudXYZI());
  transformLidar(_state.rot_end, _state.pos_end, feats_down_body, world_lidar);
  for (size_t i = 0; i < world_lidar->points.size(); i++) {
    voxelmap_manager->pv_list_[i].point_w << world_lidar->points[i].x, world_lidar->points[i].y,
        world_lidar->points[i].z;
    M3D point_crossmat = voxelmap_manager->cross_mat_list_[i];
    M3D var = voxelmap_manager->body_cov_list_[i];
    var = (_state.rot_end * extR) * var * (_state.rot_end * extR).transpose()
          + (-point_crossmat) * _state.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose()
          + _state.cov.block<3, 3>(3, 3);
    voxelmap_manager->pv_list_[i].var = var;
  }
  auto world_lidar_end = std::chrono::steady_clock::now();

  auto update_voxel_begin = std::chrono::steady_clock::now();
  voxelmap_manager->UpdateVoxelMap(voxelmap_manager->pv_list_);
  auto update_voxel_end = std::chrono::steady_clock::now();
  if (verbose_timing_en)
    std::cout << "[ LIO ] Update Voxel Map" << std::endl;
  _pv_list = voxelmap_manager->pv_list_;

  double t4 = omp_get_wtime();

  auto sliding_begin = std::chrono::steady_clock::now();
  if (voxelmap_manager->config_setting_.map_sliding_en) {
    voxelmap_manager->mapSliding();
  }
  auto sliding_end = std::chrono::steady_clock::now();
  PointCloudXYZI::Ptr laserCloudFullRes(dense_map_en ? feats_undistort : feats_down_body);
  int size = laserCloudFullRes->points.size();
  PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));

  auto publish_cloud_prep_begin = std::chrono::steady_clock::now();
  for (int i = 0; i < size; i++) {
    RGBpointBodyToWorld(&laserCloudFullRes->points[i], &laserCloudWorld->points[i]);
  }
  *pcl_w_wait_pub = *laserCloudWorld;
  auto publish_cloud_prep_end = std::chrono::steady_clock::now();

  auto publish_begin = std::chrono::steady_clock::now();
  if (!img_en)
    publish_frame_world(pubLaserCloudFullRes, pubLaserCloudIntensity, pubLaserCloudRGB, vio_manager);
  if (pub_effect_point_en)
    publish_effect_world(pubLaserCloudEffect, voxelmap_manager->ptpl_list_);
  const auto pub_end = std::chrono::steady_clock::now();
  LIV_TIMING_LOG(this->node->get_logger(), "[handleLIO] publish_effect_world: %.3f ms",
              ToMilliseconds(pub_end - sliding_end));
  if (voxelmap_manager->config_setting_.is_pub_plane_map_)
    voxelmap_manager->pubVoxelMap();
  publish_path(pubPath);
  publish_mavros(mavros_pose_publisher);
  auto publish_end = std::chrono::steady_clock::now();

  LIV_TIMING_LOG(
      this->node->get_logger(),
      "[handleLIO] downsample: %.3f ms, transform_feats: %.3f ms, state_estimation: %.3f ms, publish_odom: %.3f ms, "
      "world_lidar: %.3f ms, update_voxel: %.3f ms, map_sliding: %.3f ms, publish_prep: %.3f ms, publish: %.3f ms, "
      "total: %.3f ms",
      ToMilliseconds(downsample_end - downsample_begin), ToMilliseconds(transform_end - transform_begin),
      ToMilliseconds(state_estimation_end - state_estimation_begin),
      ToMilliseconds(publish_odom_end - publish_odom_begin), ToMilliseconds(world_lidar_end - world_lidar_begin),
      ToMilliseconds(update_voxel_end - update_voxel_begin), ToMilliseconds(sliding_end - sliding_begin),
      ToMilliseconds(publish_cloud_prep_end - publish_cloud_prep_begin), ToMilliseconds(publish_end - publish_begin),
      ToMilliseconds(std::chrono::steady_clock::now() - handle_lio_begin));

  frame_num++;
  aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t4 - t0) / frame_num;

  // aver_time_icp = aver_time_icp * (frame_num - 1) / frame_num + (t2 - t1) / frame_num;
  // aver_time_map_inre = aver_time_map_inre * (frame_num - 1) / frame_num + (t4 - t3) / frame_num;
  // aver_time_solve = aver_time_solve * (frame_num - 1) / frame_num + (solve_time) / frame_num;
  // aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1) / frame_num + solve_const_H_time / frame_num;
  // printf("[ mapping time ]: per scan: propagation %0.6f downsample: %0.6f match: %0.6f solve: %0.6f  ICP: %0.6f  map
  // incre: %0.6f total: %0.6f \n"
  //         "[ mapping time ]: average: icp: %0.6f construct H: %0.6f, total: %0.6f \n",
  //         t_prop - t0, t1 - t_prop, match_time, solve_time, t3 - t1, t5 - t3, t5 - t0, aver_time_icp,
  //         aver_time_const_H_time, aver_time_consu);

  // printf("\033[1;36m[ LIO mapping time ]: current scan: icp: %0.6f secs, map incre: %0.6f secs, total: %0.6f
  // secs.\033[0m\n"
  //         "\033[1;36m[ LIO mapping time ]: average: icp: %0.6f secs, map incre: %0.6f secs, total: %0.6f
  //         secs.\033[0m\n", t2 - t1, t4 - t3, t4 - t0, aver_time_icp, aver_time_map_inre, aver_time_consu);
  if (verbose_timing_en) {
    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
    printf("\033[1;34m|                         LIO Mapping Time                    |\033[0m\n");
    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
    printf("\033[1;34m| %-29s | %-27s |\033[0m\n", "Algorithm Stage", "Time (secs)");
    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
    printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "DownSample", t_down - t0);
    printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "ICP", t2 - t1);
    printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "updateVoxelMap", t4 - t3);
    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
    printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "Current Total Time", t4 - t0);
    printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "Average Total Time", aver_time_consu);
    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  }

  euler_cur = RotMtoEuler(_state.rot_end);
  if (dump_state_log_en) {
    fout_out << std::setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " "
             << euler_cur.transpose() * 57.3 << " " << _state.pos_end.transpose() << " " << _state.vel_end.transpose()
             << " " << _state.bias_g.transpose() << " " << _state.bias_a.transpose() << " "
             << V3D(_state.inv_expo_time, 0, 0).transpose() << " " << feats_undistort->points.size() << std::endl;
  }
}

void LIVMapper::savePCD() {
  if (pcd_save_en && (pcl_wait_save->points.size() > 0 || pcl_wait_save_intensity->points.size() > 0)
      && pcd_save_interval < 0) {
    std::string raw_points_dir = std::string(ROOT_DIR) + "Log/PCD/all_raw_points.pcd";
    std::string downsampled_points_dir = std::string(ROOT_DIR) + "Log/PCD/all_downsampled_points.pcd";
    pcl::PCDWriter pcd_writer;

    if (img_en) {
      pcl::PointCloud<pcl::PointXYZRGB>::Ptr downsampled_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
      pcl::VoxelGrid<pcl::PointXYZRGB> voxel_filter;
      voxel_filter.setInputCloud(pcl_wait_save);
      voxel_filter.setLeafSize(filter_size_pcd, filter_size_pcd, filter_size_pcd);
      voxel_filter.filter(*downsampled_cloud);

      pcd_writer.writeBinary(raw_points_dir, *pcl_wait_save);  // Save the raw point cloud data
      std::cout << GREEN << "Raw point cloud data saved to: " << raw_points_dir
                << " with point count: " << pcl_wait_save->points.size() << RESET << std::endl;

      pcd_writer.writeBinary(downsampled_points_dir, *downsampled_cloud);  // Save the downsampled point cloud data
      std::cout << GREEN << "Downsampled point cloud data saved to: " << downsampled_points_dir
                << " with point count after filtering: " << downsampled_cloud->points.size() << RESET << std::endl;

      if (colmap_output_en) {
        fout_points << "# 3D point list with one line of data per point\n";
        fout_points << "#  POINT_ID, X, Y, Z, R, G, B, ERROR\n";
        for (size_t i = 0; i < downsampled_cloud->size(); ++i) {
          const auto& point = downsampled_cloud->points[i];
          fout_points << i << " " << std::fixed << std::setprecision(6) << point.x << " " << point.y << " " << point.z
                      << " " << static_cast<int>(point.r) << " " << static_cast<int>(point.g) << " "
                      << static_cast<int>(point.b) << " " << 0 << std::endl;
        }
      }
    } else {
      pcd_writer.writeBinary(raw_points_dir, *pcl_wait_save_intensity);
      std::cout << GREEN << "Raw point cloud data saved to: " << raw_points_dir
                << " with point count: " << pcl_wait_save_intensity->points.size() << RESET << std::endl;
    }
  }
}

void LIVMapper::run(rclcpp::Node::SharedPtr& node) {
  rclcpp::WallRate rate(1000);
  while (rclcpp::ok()) {
    processOnce();
    rate.sleep();
  }
  savePCD();
}

void LIVMapper::processOnce(bool spin_node) {
  auto loop_begin = std::chrono::steady_clock::now();
  auto spin_begin = std::chrono::steady_clock::now();
  if (spin_node) rclcpp::spin_some(this->node);
  auto spin_end = std::chrono::steady_clock::now();
  auto sync_begin = std::chrono::steady_clock::now();
  bool synced = sync_packages(LidarMeasures);
  auto sync_end = std::chrono::steady_clock::now();
  if (!synced) {
    if (ToMilliseconds(spin_end - spin_begin) > 100) {
      LIV_TIMING_LOG(this->node->get_logger(),
          "[run] spin_some: %.3f ms, sync_packages: %.3f ms (not ready), buffers lidar=%zu imu=%zu img=%zu, loop: %.3f ms",
          ToMilliseconds(spin_end - spin_begin), ToMilliseconds(sync_end - sync_begin),
          lid_raw_data_buffer.size(), imu_buffer.size(), img_buffer.size(), ToMilliseconds(sync_end - loop_begin));
    }
    return;
  }
  auto first_frame_begin = std::chrono::steady_clock::now();
  handleFirstFrame();
  auto first_frame_end = std::chrono::steady_clock::now();
  auto imu_begin = std::chrono::steady_clock::now();
  processImu();
  auto imu_end = std::chrono::steady_clock::now();
  auto mapping_begin = std::chrono::steady_clock::now();
  stateEstimationAndMapping();
  auto mapping_end = std::chrono::steady_clock::now();
  LIV_TIMING_LOG(this->node->get_logger(),
      "[run] spin_some: %.3f ms, sync_packages: %.3f ms, handleFirstFrame: %.3f ms, processImu: %.3f ms, stateEstimationAndMapping: %.3f ms, buffers lidar=%zu imu=%zu img=%zu, loop: %.3f ms",
      ToMilliseconds(spin_end - spin_begin), ToMilliseconds(sync_end - sync_begin),
      ToMilliseconds(first_frame_end - first_frame_begin), ToMilliseconds(imu_end - imu_begin),
      ToMilliseconds(mapping_end - mapping_begin), lid_raw_data_buffer.size(), imu_buffer.size(),
      img_buffer.size(), ToMilliseconds(mapping_end - loop_begin));
}

void LIVMapper::prop_imu_once(StatesGroup& imu_prop_state, const double dt, V3D acc_avr, V3D angvel_avr) {
  double mean_acc_norm = p_imu->IMU_mean_acc_norm;
  acc_avr = acc_avr * G_m_s2 / mean_acc_norm - imu_prop_state.bias_a;
  angvel_avr -= imu_prop_state.bias_g;

  M3D Exp_f = Exp(angvel_avr, dt);
  /* propogation of IMU attitude */
  imu_prop_state.rot_end = imu_prop_state.rot_end * Exp_f;

  /* Specific acceleration (global frame) of IMU */
  V3D acc_imu = imu_prop_state.rot_end * acc_avr
                + V3D(imu_prop_state.gravity[0], imu_prop_state.gravity[1], imu_prop_state.gravity[2]);

  /* propogation of IMU */
  imu_prop_state.pos_end = imu_prop_state.pos_end + imu_prop_state.vel_end * dt + 0.5 * acc_imu * dt * dt;

  /* velocity of IMU */
  imu_prop_state.vel_end = imu_prop_state.vel_end + acc_imu * dt;
}

void LIVMapper::imu_prop_callback() {
  if (p_imu->imu_need_init || !new_imu || !ekf_finish_once) {
    return;
  }
  mtx_buffer_imu_prop.lock();
  new_imu = false;  // 控制 propagate 频率和 IMU 频率一致
  if (imu_prop_enable && !prop_imu_buffer.empty()) {
    if (state_update_flg) {
      imu_propagate = latest_ekf_state;
      // drop all useless imu pkg
      while ((!prop_imu_buffer.empty() && stamp2Sec(prop_imu_buffer.front().header.stamp) < latest_ekf_time)) {
        prop_imu_buffer.pop_front();
      }
      last_t_from_lidar_end_time = 0;
      for (int i = 0; i < prop_imu_buffer.size(); i++) {
        double t_from_lidar_end_time = stamp2Sec(prop_imu_buffer[i].header.stamp) - latest_ekf_time;
        double dt = t_from_lidar_end_time - last_t_from_lidar_end_time;
        // cout << "prop dt" << dt << ", " << t_from_lidar_end_time << ", " << last_t_from_lidar_end_time << endl;
        V3D acc_imu(prop_imu_buffer[i].linear_acceleration.x, prop_imu_buffer[i].linear_acceleration.y,
                    prop_imu_buffer[i].linear_acceleration.z);
        V3D omg_imu(prop_imu_buffer[i].angular_velocity.x, prop_imu_buffer[i].angular_velocity.y,
                    prop_imu_buffer[i].angular_velocity.z);
        prop_imu_once(imu_propagate, dt, acc_imu, omg_imu);
        last_t_from_lidar_end_time = t_from_lidar_end_time;
      }
      state_update_flg = false;
    } else {
      V3D acc_imu(newest_imu.linear_acceleration.x, newest_imu.linear_acceleration.y, newest_imu.linear_acceleration.z);
      V3D omg_imu(newest_imu.angular_velocity.x, newest_imu.angular_velocity.y, newest_imu.angular_velocity.z);
      double t_from_lidar_end_time = stamp2Sec(newest_imu.header.stamp) - latest_ekf_time;
      double dt = t_from_lidar_end_time - last_t_from_lidar_end_time;
      prop_imu_once(imu_propagate, dt, acc_imu, omg_imu);
      last_t_from_lidar_end_time = t_from_lidar_end_time;
    }

    const V3D vel_i = imu_propagate.vel_end;
    const tf2::Transform world_to_state = fast_livo::frame_transforms::makeTransform(
        imu_propagate.rot_end, imu_propagate.pos_end);

    tf2::Transform world_to_publish;
    const rclcpp::Time stamp(newest_imu.header.stamp);
    if (computePublishedTransform(world_to_state, stamp, world_to_publish)) {
      imu_prop_odom.header.frame_id = world_frame_id;
      imu_prop_odom.child_frame_id = publishedChildFrame();
      imu_prop_odom.header.stamp = newest_imu.header.stamp;
      imu_prop_odom.pose.pose.position.x = world_to_publish.getOrigin().x();
      imu_prop_odom.pose.pose.position.y = world_to_publish.getOrigin().y();
      imu_prop_odom.pose.pose.position.z = world_to_publish.getOrigin().z();
      imu_prop_odom.pose.pose.orientation = tf2::toMsg(world_to_publish.getRotation());
      fillPoseCovariance(imu_propagate, world_to_publish, imu_prop_odom.pose.covariance);
      imu_prop_odom.twist = geometry_msgs::msg::TwistWithCovariance();
      if (publish_frame_id.empty() || publish_frame_id == body_frame_id) {
        const V3D angular_velocity_state(newest_imu.angular_velocity.x - imu_propagate.bias_g.x(),
                                         newest_imu.angular_velocity.y - imu_propagate.bias_g.y(),
                                         newest_imu.angular_velocity.z - imu_propagate.bias_g.z());
        const tf2::Transform state_to_body = world_to_state.inverse() * world_to_publish;
        const auto body_twist = fast_livo::frame_transforms::transformRigidBodyTwist(
            vel_i, angular_velocity_state, imu_propagate.rot_end, state_to_body);
        imu_prop_odom.twist.twist.linear.x = body_twist.linear.x();
        imu_prop_odom.twist.twist.linear.y = body_twist.linear.y();
        imu_prop_odom.twist.twist.linear.z = body_twist.linear.z();
        imu_prop_odom.twist.twist.angular.x = body_twist.angular.x();
        imu_prop_odom.twist.twist.angular.y = body_twist.angular.y();
        imu_prop_odom.twist.twist.angular.z = body_twist.angular.z();
      }
      pubImuPropOdom->publish(imu_prop_odom);
    }
  }
  mtx_buffer_imu_prop.unlock();
}

void LIVMapper::transformLidar(const Eigen::Matrix3d rot, const Eigen::Vector3d t,
                               const PointCloudXYZI::Ptr& input_cloud, PointCloudXYZI::Ptr& trans_cloud) {
  PointCloudXYZI().swap(*trans_cloud);
  trans_cloud->reserve(input_cloud->size());
  for (size_t i = 0; i < input_cloud->size(); i++) {
    pcl::PointXYZINormal p_c = input_cloud->points[i];
    Eigen::Vector3d p(p_c.x, p_c.y, p_c.z);
    p = (rot * (extR * p + extT) + t);
    PointType pi;
    pi.x = p(0);
    pi.y = p(1);
    pi.z = p(2);
    pi.intensity = p_c.intensity;
    trans_cloud->points.push_back(pi);
  }
}

void LIVMapper::pointBodyToWorld(const PointType& pi, PointType& po) {
  V3D p_body(pi.x, pi.y, pi.z);
  V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
  po.x = p_global(0);
  po.y = p_global(1);
  po.z = p_global(2);
  po.intensity = pi.intensity;
}

template <typename T>
void LIVMapper::pointBodyToWorld(const Matrix<T, 3, 1>& pi, Matrix<T, 3, 1>& po) {
  V3D p_body(pi[0], pi[1], pi[2]);
  V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
  po[0] = p_global(0);
  po[1] = p_global(1);
  po[2] = p_global(2);
}

template <typename T>
Matrix<T, 3, 1> LIVMapper::pointBodyToWorld(const Matrix<T, 3, 1>& pi) {
  V3D p(pi[0], pi[1], pi[2]);
  p = (_state.rot_end * (extR * p + extT) + _state.pos_end);
  Eigen::Matrix<T, 3, 1> po(p[0], p[1], p[2]);
  return po;
}

void LIVMapper::RGBpointBodyToWorld(PointType const* const pi, PointType* const po) {
  V3D p_body(pi->x, pi->y, pi->z);
  V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
  po->x = p_global(0);
  po->y = p_global(1);
  po->z = p_global(2);
  po->intensity = pi->intensity;
}

void LIVMapper::standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) {
  if (!lidar_en)
    return;
  observeLidarMessageFrame(msg->header.frame_id);
  static auto last_std_pcl_cbk_time = std::chrono::time_point<std::chrono::steady_clock> {};
  static double last_std_lidar_header_time = -1.0;
  auto std_pcl_cbk_now = std::chrono::steady_clock::now();
  if (last_std_pcl_cbk_time != std::chrono::time_point<std::chrono::steady_clock> {}) {
    double interval_ms = std::chrono::duration<double, std::milli>(std_pcl_cbk_now - last_std_pcl_cbk_time).count();
    LIV_TIMING_LOG(this->node->get_logger(), "[standard_pcl_cbk] arrival interval: %.3f ms", interval_ms);
  }
  last_std_pcl_cbk_time = std_pcl_cbk_now;

  double cur_head_time = stamp2Sec(msg->header.stamp) + lidar_time_offset;
  if (last_std_lidar_header_time >= 0.0) {
    LIV_TIMING_LOG(this->node->get_logger(), "[standard_pcl_cbk] lidar header interval: %.3f ms",
                (cur_head_time - last_std_lidar_header_time) * 1000.0);
  }
  last_std_lidar_header_time = cur_head_time;

  auto wait_begin = std::chrono::steady_clock::now();
  mtx_buffer.lock();
  auto lock_acquired = std::chrono::steady_clock::now();
  LIV_TIMING_LOG(this->node->get_logger(), "[standard_pcl_cbk] mtx_buffer wait: %.3f ms",
              ToMilliseconds(lock_acquired - wait_begin));

  // cout<<"got feature"<<endl;
  if (cur_head_time < last_timestamp_lidar) {
    RCLCPP_ERROR(this->node->get_logger(), "lidar loop back, clear buffer");
    lid_raw_data_buffer.clear();
  }
  // ROS_INFO("get point cloud at time: %.6f", stamp2Sec(msg->header.stamp));
  PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
  p_pre->process(msg, ptr);
  lid_raw_data_buffer.push_back(ptr);
  lid_header_time_buffer.push_back(cur_head_time);
  last_timestamp_lidar = cur_head_time;
  LIV_TIMING_LOG(this->node->get_logger(), "RGBpointBodyToWorld Update lidar stamp to %.6f", last_timestamp_lidar);
  LIV_TIMING_LOG(this->node->get_logger(), "[standard_pcl_cbk] buffers lidar=%zu imu=%zu img=%zu",
              lid_raw_data_buffer.size(), imu_buffer.size(), img_buffer.size());

  auto unlock_time = std::chrono::steady_clock::now();
  LIV_TIMING_LOG(this->node->get_logger(), "[standard_pcl_cbk] mtx_buffer hold: %.3f ms",
              ToMilliseconds(unlock_time - lock_acquired));
  mtx_buffer.unlock();
  sig_buffer.notify_all();
}

void LIVMapper::livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr& msg_in) {
  if (!lidar_en) {
    // TODO 第一次打印提示日志
    return;
  }
  observeLidarMessageFrame(msg_in->header.frame_id);
  static auto last_livox_cbk_time = std::chrono::time_point<std::chrono::steady_clock> {};
  static double last_livox_header_time = -1.0;
  auto livox_cbk_now = std::chrono::steady_clock::now();
  if (last_livox_cbk_time != std::chrono::time_point<std::chrono::steady_clock> {}) {
    double interval_ms = std::chrono::duration<double, std::milli>(livox_cbk_now - last_livox_cbk_time).count();
    LIV_TIMING_LOG(this->node->get_logger(), "[livox_pcl_cbk] arrival interval: %.3f ms", interval_ms);
  }
  last_livox_cbk_time = livox_cbk_now;
  double latency = (this->node->now() - msg_in->header.stamp).seconds();
  double cur_head_time = stamp2Sec(msg_in->header.stamp);
  if (last_livox_header_time >= 0.0) {
    LIV_TIMING_LOG(this->node->get_logger(), "[livox_pcl_cbk] lidar header interval: %.3f ms",
                (cur_head_time - last_livox_header_time) * 1000.0);
  }
  last_livox_header_time = cur_head_time;

  auto wait_begin = std::chrono::steady_clock::now();
  mtx_buffer.lock();
  auto lock_acquired = std::chrono::steady_clock::now();
  LIV_TIMING_LOG(this->node->get_logger(), "[livox_pcl_cbk] mtx_buffer wait: %.3f ms",
              ToMilliseconds(lock_acquired - wait_begin));

  livox_ros_driver2::msg::CustomMsg::SharedPtr msg(new livox_ros_driver2::msg::CustomMsg(*msg_in));
  // if ((abs(stamp2Sec(msg->header.stamp) - last_timestamp_lidar) > 0.2 && last_timestamp_lidar > 0) || sync_jump_flag)
  // {
  //   ROS_WARN("lidar jumps %.3f\n", stamp2Sec(msg->header.stamp) - last_timestamp_lidar);
  //   sync_jump_flag = true;
  //   msg->header.stamp = rclcpp::Time().fromSec(last_timestamp_lidar + 0.1);
  // }
  if (abs(last_timestamp_imu - stamp2Sec(msg->header.stamp)) > 1.0 && !imu_buffer.empty()) {
    double timediff_imu_wrt_lidar = last_timestamp_imu - stamp2Sec(msg->header.stamp);
    RCLCPP_INFO(this->node->get_logger(),
                "\033[95mSelf sync IMU and LiDAR, message latency is %.10lf, HARD time lag is %.10lf \n\033[0m",
                latency, timediff_imu_wrt_lidar - 0.100);
    // imu_time_offset = timediff_imu_wrt_lidar;
  }

  LIV_TIMING_LOG(this->node->get_logger(), "Get LiDAR, its header time: %.6f", cur_head_time);
  if (cur_head_time < last_timestamp_lidar) {
    RCLCPP_ERROR(this->node->get_logger(), "lidar loop back, clear buffer");
    lid_raw_data_buffer.clear();
  }
  LIV_TIMING_LOG(this->node->get_logger(), "get point cloud at time: %.6f", stamp2Sec(msg->header.stamp));
  // 格式转换并做体素滤波
  PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
  p_pre->process(msg, ptr);

  if (!ptr || ptr->empty()) {
    RCLCPP_ERROR(this->node->get_logger(), "Received an empty point cloud");
    auto unlock_time = std::chrono::steady_clock::now();
    LIV_TIMING_LOG(this->node->get_logger(), "[livox_pcl_cbk] mtx_buffer hold: %.3f ms",
                ToMilliseconds(unlock_time - lock_acquired));
    mtx_buffer.unlock();
    return;
  }

  lid_raw_data_buffer.push_back(ptr);
  lid_header_time_buffer.push_back(cur_head_time);
  last_timestamp_lidar = cur_head_time;
  LIV_TIMING_LOG(this->node->get_logger(), "livox_pcl_cbk: Update lidar stamp to %.6f", last_timestamp_lidar);
  LIV_TIMING_LOG(this->node->get_logger(), "[livox_pcl_cbk] buffers lidar=%zu imu=%zu img=%zu", lid_raw_data_buffer.size(),
              imu_buffer.size(), img_buffer.size());

  auto unlock_time = std::chrono::steady_clock::now();
  LIV_TIMING_LOG(this->node->get_logger(), "[livox_pcl_cbk] mtx_buffer hold: %.3f ms",
              ToMilliseconds(unlock_time - lock_acquired));
  mtx_buffer.unlock();
  sig_buffer.notify_all();
}

void LIVMapper::imu_cbk(const sensor_msgs::msg::Imu::ConstSharedPtr& msg_in) {
  if (!imu_en)
    return;

  observeImuMessageFrame(msg_in->header.frame_id);

  if (last_timestamp_lidar < 0.0)
    return;
  static auto last_imu_cbk_time = std::chrono::time_point<std::chrono::steady_clock> {};
  auto now = std::chrono::steady_clock::now();
  if (last_imu_cbk_time != std::chrono::time_point<std::chrono::steady_clock> {}) {
    double interval_ms = std::chrono::duration<double, std::milli>(now - last_imu_cbk_time).count();
    if (interval_ms > 10.0) {
      LIV_TIMING_LOG(this->node->get_logger(), "[imu_cbk] interval: %.3f ms", interval_ms);
    }
  }
  last_imu_cbk_time = now;
  double latency = (this->node->now() - msg_in->header.stamp).seconds();
  // RCLCPP_INFO(this->node->get_logger(), "get imu at time: %.6f", stamp2Sec(msg_in->header.stamp));
  sensor_msgs::msg::Imu::SharedPtr msg(new sensor_msgs::msg::Imu(*msg_in));
  msg->header.stamp = sec2Stamp(stamp2Sec(msg->header.stamp) - imu_time_offset);
  double timestamp = stamp2Sec(msg->header.stamp);

  if (fabs(last_timestamp_lidar - timestamp) > 0.5 && (!ros_driver_fix_en)) {
    RCLCPP_WARN(this->node->get_logger(), "IMU and LiDAR not synced!, message latency: %.10lf delta time: %lf .\n",
                latency, last_timestamp_lidar - timestamp);
  }

  if (ros_driver_fix_en)
    timestamp += std::round(last_timestamp_lidar - timestamp);
  msg->header.stamp = sec2Stamp(timestamp);

  auto wait_begin = std::chrono::steady_clock::now();
  mtx_buffer.lock();
  auto lock_acquired = std::chrono::steady_clock::now();
  double wait_buffer = ToMilliseconds(lock_acquired - wait_begin);
  if (wait_buffer > 2) {
    LIV_TIMING_LOG(this->node->get_logger(), "[imu_cbk] mtx_buffer wait: %.3f ms", wait_buffer);
  }

  if (last_timestamp_imu > 0.0 && timestamp < last_timestamp_imu) {
    double unlock_time = ToMilliseconds(std::chrono::steady_clock::now() - lock_acquired);
    if (unlock_time > 2) {
      LIV_TIMING_LOG(this->node->get_logger(), "[imu_cbk] mtx_buffer hold: %.3f ms", unlock_time);
    }
    mtx_buffer.unlock();
    sig_buffer.notify_all();
    RCLCPP_ERROR(this->node->get_logger(), "imu loop back, offset: %lf \n", last_timestamp_imu - timestamp);
    return;
  }

  if (last_timestamp_imu > 0.0 && timestamp > last_timestamp_imu + 0.2) {
    RCLCPP_WARN(this->node->get_logger(), "imu time stamp Jumps %0.4lf seconds \n", timestamp - last_timestamp_imu);
    double wait_mutex_cost = ToMilliseconds(std::chrono::steady_clock::now() - lock_acquired);
    if (wait_mutex_cost > 1) {
      LIV_TIMING_LOG(this->node->get_logger(), "[imu_cbk] mtx_buffer hold: %.3f ms", wait_mutex_cost);
    }
    mtx_buffer.unlock();
    sig_buffer.notify_all();
    return;
  }

  last_timestamp_imu = timestamp;

  imu_buffer.push_back(msg);
  if (imu_buffer.size() > 200) {
    cout << std::fixed << std::setprecision(9) << "got imu: " << timestamp << ", imu size " << imu_buffer.size()
         << endl;
  }
  double hold_mutex_duration = ToMilliseconds(std::chrono::steady_clock::now() - lock_acquired);
  if (hold_mutex_duration > 2) {
    LIV_TIMING_LOG(this->node->get_logger(), "[imu_cbk] buffers lidar=%zu imu=%zu img=%zu", lid_raw_data_buffer.size(),
                imu_buffer.size(), img_buffer.size());
    LIV_TIMING_LOG(this->node->get_logger(), "[imu_cbk] mtx_buffer hold: %.3f ms", hold_mutex_duration);
  }
  mtx_buffer.unlock();
  if (imu_prop_enable) {
    mtx_buffer_imu_prop.lock();
    if (imu_prop_enable && !p_imu->imu_need_init) {
      prop_imu_buffer.push_back(*msg);
    }
    newest_imu = *msg;
    new_imu = true;
    mtx_buffer_imu_prop.unlock();
  }
  sig_buffer.notify_all();
  double cost_ms = ToMilliseconds(std::chrono::steady_clock::now() - now);
  if (cost_ms > 1) {
    LIV_TIMING_LOG(this->node->get_logger(), "IMU callback cost: %.3f milliseconds", cost_ms);
  }
}

cv::Mat LIVMapper::getImageFromMsg(const sensor_msgs::msg::Image::ConstSharedPtr& img_msg) {
  cv::Mat img;
  img = cv_bridge::toCvCopy(img_msg, "bgr8")->image;
  return img;
}

// static int i = 0;
void LIVMapper::img_cbk(const sensor_msgs::msg::Image::ConstSharedPtr& msg_in) {
  if (!img_en)
    return;
  if (enable_image_processing) {
    RCLCPP_DEBUG(node->get_logger(), "Skipping raw image processing");
    return;
  }
  static auto last_img_cbk_time = std::chrono::time_point<std::chrono::steady_clock> {};
  auto img_cbk_now = std::chrono::steady_clock::now();
  if (last_img_cbk_time != std::chrono::time_point<std::chrono::steady_clock> {}) {
    double interval_ms = std::chrono::duration<double, std::milli>(img_cbk_now - last_img_cbk_time).count();
    if (interval_ms > 5)
      LIV_TIMING_LOG(this->node->get_logger(), "[img_cbk] interval: %.3f ms", interval_ms);
  }
  last_img_cbk_time = img_cbk_now;
  sensor_msgs::msg::Image::SharedPtr msg(new sensor_msgs::msg::Image(*msg_in));
  // if ((abs(stamp2Sec(msg->header.stamp) - last_timestamp_img) > 0.2 && last_timestamp_img > 0) || sync_jump_flag)
  // {
  //   RCLCPP_WARN(this->node->get_logger(), "img jumps %.3f\n", stamp2Sec(msg->header.stamp) - last_timestamp_img);
  //   sync_jump_flag = true;
  //   msg->header.stamp = rclcpp::Time().fromSec(last_timestamp_img + 0.1);
  // }

  // Hiliti2022 40Hz
  // if (hilti_en)
  // {
  //   i++;
  //   if (i % 4 != 0) return;
  // }
  // double msg_header_time =  stamp2Sec(msg->header.stamp);
  double msg_header_time = stamp2Sec(msg->header.stamp) + img_time_offset;
  if (abs(msg_header_time - last_timestamp_img) < 0.001)
    return;
  LIV_TIMING_LOG(this->node->get_logger(), "Get image, its header time: %.6f", msg_header_time);
  if (last_timestamp_lidar < 0)
    return;

  if (msg_header_time < last_timestamp_img) {
    RCLCPP_ERROR(this->node->get_logger(), "image loop back. \n");
    return;
  }

  auto wait_begin = std::chrono::steady_clock::now();
  mtx_buffer.lock();
  auto lock_acquired = std::chrono::steady_clock::now();
  LIV_TIMING_LOG(this->node->get_logger(), "[img_cbk] mtx_buffer wait: %.3f ms",
              ToMilliseconds(lock_acquired - wait_begin));

  double img_time_correct = msg_header_time;  // last_timestamp_lidar + 0.105;

  if (img_time_correct - last_timestamp_img < 0.02) {
    RCLCPP_WARN(this->node->get_logger(), "Image need Jumps: %.6f", img_time_correct);
    auto unlock_time = std::chrono::steady_clock::now();
    LIV_TIMING_LOG(this->node->get_logger(), "[img_cbk] mtx_buffer hold: %.3f ms",
                ToMilliseconds(unlock_time - lock_acquired));
    mtx_buffer.unlock();
    sig_buffer.notify_all();
    return;
  }

  auto t_decode = std::chrono::steady_clock::now();
  cv::Mat img_cur = getImageFromMsg(msg);
  double decode_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_decode).count();
  LIV_TIMING_LOG(this->node->get_logger(), "[img_cbk] toCvCopy: %.3f ms", decode_ms);
  img_buffer.push_back(img_cur);
  img_time_buffer.push_back(img_time_correct);

  // ROS_INFO("Correct Image time: %.6f", img_time_correct);

  last_timestamp_img = img_time_correct;
  LIV_TIMING_LOG(this->node->get_logger(), "[img_cbk] active, buffers lidar=%zu imu=%zu img=%zu",
              lid_raw_data_buffer.size(), imu_buffer.size(), img_buffer.size());
  // cv::imshow("img", img);
  // cv::waitKey(1);
  // cout<<"last_timestamp_img:::"<<last_timestamp_img<<endl;
  auto unlock_time = std::chrono::steady_clock::now();
  LIV_TIMING_LOG(this->node->get_logger(), "[img_cbk] mtx_buffer hold: %.3f ms",
              ToMilliseconds(unlock_time - lock_acquired));
  mtx_buffer.unlock();
  sig_buffer.notify_all();
}

bool LIVMapper::sync_packages(LidarMeasureGroup& meas) {
  // 必须有三个传感器才能做计算
  if (lid_raw_data_buffer.empty() && lidar_en)
    return false;
  if (img_buffer.empty() && img_en)
    return false;
  if (imu_buffer.empty() && imu_en)
    return false;

  switch (slam_mode_) {
    case ONLY_LIO: {
      if (meas.last_lio_update_time < 0.0)
        meas.last_lio_update_time = lid_header_time_buffer.front();
      if (!lidar_pushed) {
        // If not push the lidar into measurement data buffer
        meas.lidar = lid_raw_data_buffer.front();  // push the first lidar topic
        if (meas.lidar->points.size() <= 1)
          return false;

        meas.lidar_frame_beg_time = lid_header_time_buffer.front();  // generate lidar_frame_beg_time
        meas.lidar_frame_end_time =
            meas.lidar_frame_beg_time + meas.lidar->points.back().curvature / double(1000);  // calc lidar scan end time
        meas.pcl_proc_cur = meas.lidar;
        lidar_pushed = true;  // flag
      }

      if (imu_en && last_timestamp_imu < meas.lidar_frame_end_time) {  // waiting imu message needs to be
        // larger than _lidar_frame_end_time,
        // make sure complete propagate.
        // ROS_ERROR("out sync");
        return false;
      }

      struct MeasureGroup m;  // standard method to keep imu message.

      m.imu.clear();
      m.lio_time = meas.lidar_frame_end_time;
      mtx_buffer.lock();
      while (!imu_buffer.empty()) {
        if (stamp2Sec(imu_buffer.front()->header.stamp) > meas.lidar_frame_end_time)
          break;
        m.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
      }
      lid_raw_data_buffer.pop_front();
      lid_header_time_buffer.pop_front();
      mtx_buffer.unlock();
      sig_buffer.notify_all();

      meas.lio_vio_flg = LIO;  // process lidar topic, so timestamp should be lidar scan end.
      meas.measures.push_back(m);
      // ROS_INFO("ONlY HAS LiDAR and IMU, NO IMAGE!");
      lidar_pushed = false;  // sync one whole lidar scan.
      return true;

      break;
    }

    case LIVO: {
      /*** For LIVO mode, the time of LIO update is set to be the same as VIO, LIO
       * first than VIO imediatly ***/
      EKF_STATE last_lio_vio_flg = meas.lio_vio_flg;
      // double t0 = omp_get_wtime();
      switch (last_lio_vio_flg) {
        // double img_capture_time = meas.lidar_frame_beg_time + exposure_time_init;
        case WAIT:
        case VIO: {
          // printf("!!! meas.lio_vio_flg: %d \n", meas.lio_vio_flg);
          double img_capture_time = img_time_buffer.front() + exposure_time_init;
          /*** has img topic, but img topic timestamp larger than lidar end time,
           * process lidar topic. After LIO update, the meas.lidar_frame_end_time
           * will be refresh. ***/
          if (meas.last_lio_update_time < 0.0)
            meas.last_lio_update_time = lid_header_time_buffer.front();
          // printf("[ Data Cut ] wait \n");
          // printf("[ Data Cut ] last_lio_update_time: %lf \n",
          // meas.last_lio_update_time);

          double lid_newest_time =
              lid_header_time_buffer.back() + lid_raw_data_buffer.back()->points.back().curvature / double(1000);
          double imu_newest_time = stamp2Sec(imu_buffer.back()->header.stamp);

          if (img_capture_time < meas.last_lio_update_time + 0.00001) {
            img_buffer.pop_front();
            img_time_buffer.pop_front();
            RCLCPP_ERROR(this->node->get_logger(), "[ Data Cut ] Throw one image frame! \n");
            return false;
          }

          if (img_capture_time > lid_newest_time || img_capture_time > imu_newest_time) {
            // RCLCPP_ERROR(this->node->get_logger(), "lost first camera frame");
            // printf("img_capture_time, lid_newest_time, imu_newest_time: %lf , %lf
            // , %lf \n", img_capture_time, lid_newest_time, imu_newest_time);
            return false;
          }

          struct MeasureGroup m;

          // printf("[ Data Cut ] LIO \n");
          // printf("[ Data Cut ] img_capture_time: %lf \n", img_capture_time);
          m.imu.clear();
          m.lio_time = img_capture_time;
          mtx_buffer.lock();
          while (!imu_buffer.empty()) {
            if (stamp2Sec(imu_buffer.front()->header.stamp) > m.lio_time)
              break;

            if (stamp2Sec(imu_buffer.front()->header.stamp) > meas.last_lio_update_time)
              m.imu.push_back(imu_buffer.front());

            imu_buffer.pop_front();
            // printf("[ Data Cut ] imu time: %lf \n",
            // stamp2Sec(imu_buffer.front()->header.stamp));
          }
          mtx_buffer.unlock();
          sig_buffer.notify_all();

          *(meas.pcl_proc_cur) = *(meas.pcl_proc_next);
          PointCloudXYZI().swap(*meas.pcl_proc_next);

          int lid_frame_num = lid_raw_data_buffer.size();
          int max_size = meas.pcl_proc_cur->size() + 24000 * lid_frame_num;
          meas.pcl_proc_cur->reserve(max_size);
          meas.pcl_proc_next->reserve(max_size);
          // deque<PointCloudXYZI::Ptr> lidar_buffer_tmp;

          while (!lid_raw_data_buffer.empty()) {
            if (lid_header_time_buffer.front() > img_capture_time)
              break;
            auto pcl(lid_raw_data_buffer.front()->points);
            double frame_header_time(lid_header_time_buffer.front());
            float max_offs_time_ms = (m.lio_time - frame_header_time) * 1000.0f;

            for (int i = 0; i < pcl.size(); i++) {
              auto pt = pcl[i];
              if (pcl[i].curvature < max_offs_time_ms) {
                pt.curvature += (frame_header_time - meas.last_lio_update_time) * 1000.0f;
                meas.pcl_proc_cur->points.push_back(pt);
              } else {
                pt.curvature += (frame_header_time - m.lio_time) * 1000.0f;
                meas.pcl_proc_next->points.push_back(pt);
              }
            }
            lid_raw_data_buffer.pop_front();
            lid_header_time_buffer.pop_front();
          }

          meas.measures.push_back(m);
          meas.lio_vio_flg = LIO;
          // meas.last_lio_update_time = m.lio_time;
          // printf("!!! meas.lio_vio_flg: %d \n", meas.lio_vio_flg);
          // printf("[ Data Cut ] pcl_proc_cur number: %d \n", meas.pcl_proc_cur
          // ->points.size()); printf("[ Data Cut ] LIO process time: %lf \n",
          // omp_get_wtime() - t0);
          return true;
        }

        case LIO: {
          double img_capture_time = img_time_buffer.front() + exposure_time_init;
          meas.lio_vio_flg = VIO;
          // printf("[ Data Cut ] VIO \n");
          meas.measures.clear();
          double imu_time = stamp2Sec(imu_buffer.front()->header.stamp);

          struct MeasureGroup m;
          m.vio_time = img_capture_time;
          m.lio_time = meas.last_lio_update_time;
          m.img = img_buffer.front();
          mtx_buffer.lock();
          // while ((!imu_buffer.empty() && (imu_time < img_capture_time)))
          // {
          //   imu_time = stamp2Sec(imu_buffer.front()->header.stamp);
          //   if (imu_time > img_capture_time) break;
          //   m.imu.push_back(imu_buffer.front());
          //   imu_buffer.pop_front();
          //   printf("[ Data Cut ] imu time: %lf \n",
          //   stamp2Sec(imu_buffer.front()->header.stamp));
          // }
          img_buffer.pop_front();
          img_time_buffer.pop_front();
          mtx_buffer.unlock();
          sig_buffer.notify_all();
          meas.measures.push_back(m);
          lidar_pushed = false;  // after VIO update, the _lidar_frame_end_time will be refresh.
          // printf("[ Data Cut ] VIO process time: %lf \n", omp_get_wtime() - t0);
          return true;
        }

        default: {
          // printf("!! WRONG EKF STATE !!");
          return false;
        }
          // return false;
      }
      break;
    }

    case ONLY_LO: {
      if (!lidar_pushed) {
        // If not in lidar scan, need to generate new meas
        if (lid_raw_data_buffer.empty())
          return false;
        meas.lidar = lid_raw_data_buffer.front();                    // push the first lidar topic
        meas.lidar_frame_beg_time = lid_header_time_buffer.front();  // generate lidar_beg_time
        meas.lidar_frame_end_time =
            meas.lidar_frame_beg_time + meas.lidar->points.back().curvature / double(1000);  // calc lidar scan end time
        lidar_pushed = true;
      }
      struct MeasureGroup m;  // standard method to keep imu message.
      m.lio_time = meas.lidar_frame_end_time;
      mtx_buffer.lock();
      lid_raw_data_buffer.pop_front();
      lid_header_time_buffer.pop_front();
      mtx_buffer.unlock();
      sig_buffer.notify_all();
      lidar_pushed = false;   // sync one whole lidar scan.
      meas.lio_vio_flg = LO;  // process lidar topic, so timestamp should be lidar scan end.
      meas.measures.push_back(m);
      return true;
      break;
    }

    default: {
      printf("!! WRONG SLAM TYPE !!");
      return false;
    }
  }
  RCLCPP_ERROR(this->node->get_logger(), "out sync");
}

rclcpp::Time LIVMapper::CurrentBackendStamp() const {
  double stamp_sec = LidarMeasures.last_lio_update_time;
  if (stamp_sec <= 0.0) {
    stamp_sec = last_timestamp_lidar;
  }
  if (stamp_sec <= 0.0) {
    return this->node->get_clock()->now();
  }
  return rclcpp::Time(static_cast<int64_t>(stamp_sec * 1e9));
}

void LIVMapper::observeImuMessageFrame(const std::string& frame_id) {
  if (frame_id.empty() || frame_id == detected_imu_message_frame_id) {
    return;
  }
  if (!detected_imu_message_frame_id.empty()) {
    RCLCPP_ERROR(node->get_logger(), "IMU message frame changed from '%s' to '%s'; estimator state frame remains '%s'",
                 detected_imu_message_frame_id.c_str(), frame_id.c_str(),
                 state_frame_id.empty() ? body_frame_id.c_str() : state_frame_id.c_str());
  } else {
    RCLCPP_INFO(node->get_logger(),
                "Detected IMU message frame '%s'; estimator state origin is configured as '%s' and is not inferred "
                "from the message header",
                frame_id.c_str(), state_frame_id.empty() ? body_frame_id.c_str() : state_frame_id.c_str());
  }
  detected_imu_message_frame_id = frame_id;
}

void LIVMapper::observeLidarMessageFrame(const std::string& frame_id) {
  if (frame_id.empty() || frame_id == detected_lidar_message_frame_id) {
    return;
  }
  if (!detected_lidar_message_frame_id.empty()) {
    RCLCPP_ERROR(node->get_logger(), "LiDAR message frame changed from '%s' to '%s'",
                 detected_lidar_message_frame_id.c_str(), frame_id.c_str());
  } else {
    RCLCPP_INFO(node->get_logger(), "Detected LiDAR message frame '%s'", frame_id.c_str());
  }
  detected_lidar_message_frame_id = frame_id;
  if (!lidar_frame_id.empty() && lidar_frame_id != frame_id) {
    RCLCPP_WARN(node->get_logger(), "Configured frames.lidar_frame_id '%s' differs from LiDAR message frame '%s'",
                lidar_frame_id.c_str(), frame_id.c_str());
  }
}

tf2::Transform LIVMapper::worldToStateTransform(const StatesGroup& state) const {
  return fast_livo::frame_transforms::makeTransform(state.rot_end, state.pos_end);
}

bool LIVMapper::resolveBodyToStateTransform(tf2::Transform& body_to_state) {
  if (body_to_state_resolved) {
    body_to_state = body_to_state_transform;
    return true;
  }

  if (state_frame_id.empty() || state_frame_id == body_frame_id) {
    body_to_state_transform.setIdentity();
    body_to_state_resolved = true;
    body_to_state = body_to_state_transform;
    return true;
  }
  if (!tf_buffer) {
    RCLCPP_ERROR_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                          "Cannot resolve %s -> %s because the TF buffer is unavailable", body_frame_id.c_str(),
                          state_frame_id.c_str());
    return false;
  }

  std::string direct_error;
  try {
    const auto body_to_state_msg =
        tf_buffer->lookupTransform(body_frame_id, state_frame_id, tf2::TimePointZero);
    tf2::fromMsg(body_to_state_msg.transform, body_to_state_transform);
    body_to_state_resolved = true;
    RCLCPP_INFO(node->get_logger(), "Resolved %s -> %s directly from TF: translation=(%.6f, %.6f, %.6f)",
                body_frame_id.c_str(), state_frame_id.c_str(), body_to_state_transform.getOrigin().x(),
                body_to_state_transform.getOrigin().y(), body_to_state_transform.getOrigin().z());
    body_to_state = body_to_state_transform;
    return true;
  } catch (const tf2::TransformException& exception) {
    direct_error = exception.what();
  }

  const std::string& effective_lidar_frame =
      lidar_frame_id.empty() ? detected_lidar_message_frame_id : lidar_frame_id;
  if (effective_lidar_frame.empty()) {
    RCLCPP_WARN_THROTTLE(
        node->get_logger(), *node->get_clock(), 5000,
        "Cannot resolve %s -> %s: direct TF failed (%s), and no frames.lidar_frame_id or LiDAR message frame is available",
        body_frame_id.c_str(), state_frame_id.c_str(), direct_error.c_str());
    return false;
  }

  try {
    const auto body_to_lidar_msg =
        tf_buffer->lookupTransform(body_frame_id, effective_lidar_frame, tf2::TimePointZero);
    tf2::Transform body_to_lidar;
    tf2::fromMsg(body_to_lidar_msg.transform, body_to_lidar);
    const tf2::Transform state_to_lidar = fast_livo::frame_transforms::makeTransform(extR, extT);
    body_to_state_transform = fast_livo::frame_transforms::deriveBodyToState(body_to_lidar, state_to_lidar);
    body_to_state_resolved = true;
    RCLCPP_INFO(node->get_logger(),
                "Derived %s -> %s from %s -> %s and T_state_lidar: translation=(%.6f, %.6f, %.6f)",
                body_frame_id.c_str(), state_frame_id.c_str(), body_frame_id.c_str(), effective_lidar_frame.c_str(),
                body_to_state_transform.getOrigin().x(), body_to_state_transform.getOrigin().y(),
                body_to_state_transform.getOrigin().z());
    body_to_state = body_to_state_transform;
    return true;
  } catch (const tf2::TransformException& exception) {
    RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                         "Cannot resolve %s -> %s: direct TF failed (%s), and %s -> %s is unavailable (%s)",
                         body_frame_id.c_str(), state_frame_id.c_str(), direct_error.c_str(), body_frame_id.c_str(),
                         effective_lidar_frame.c_str(), exception.what());
    return false;
  }
}

bool LIVMapper::computeBodyTransform(const tf2::Transform& world_to_state, tf2::Transform& world_to_body) {
  tf2::Transform body_to_state;
  if (!resolveBodyToStateTransform(body_to_state)) {
    return false;
  }
  world_to_body = world_to_state * body_to_state.inverse();
  return true;
}

const std::string& LIVMapper::publishedChildFrame() const {
  return publish_frame_id.empty() ? body_frame_id : publish_frame_id;
}

bool LIVMapper::computePublishedTransform(const tf2::Transform& world_to_state, const rclcpp::Time& stamp,
                                          tf2::Transform& world_to_publish) {
  tf2::Transform world_to_body;
  if (!computeBodyTransform(world_to_state, world_to_body)) {
    return false;
  }

  // 第二步：把 world -> body 换算成 world -> publish（可选，publish_frame_id 非空时）。
  if (publish_frame_id.empty() || publish_frame_id == body_frame_id) {
    world_to_publish = world_to_body;
    return true;
  }

  if (!tf_buffer) {
    RCLCPP_ERROR_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                          "frames.publish_frame_id is set, but the TF buffer is unavailable");
    return false;
  }

  geometry_msgs::msg::TransformStamped publish_to_body_msg;
  try {
    publish_to_body_msg = tf_buffer->lookupTransform(
        publish_frame_id, body_frame_id, stamp, rclcpp::Duration::from_seconds(publish_tf_lookup_timeout));
  } catch (const tf2::TransformException& exact_exception) {
    if (publish_tf_fallback_max_age <= 0.0) {
      RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                           "Cannot compute %s -> %s at %.6f because exact %s -> %s is unavailable: %s",
                           world_frame_id.c_str(), publish_frame_id.c_str(), stamp.seconds(), publish_frame_id.c_str(),
                           body_frame_id.c_str(), exact_exception.what());
      return false;
    }

    try {
      // An exact lookup can fail when wheel odometry trails the LiDAR scan end by a few milliseconds.
      // Use the newest buffered endpoint only when it is close enough to the requested state timestamp.
      const rclcpp::Time latest_time(0, 0, stamp.get_clock_type());
      publish_to_body_msg = tf_buffer->lookupTransform(publish_frame_id, body_frame_id, latest_time,
                                                       rclcpp::Duration::from_seconds(0.0));
      const double tf_stamp = stamp2Sec(publish_to_body_msg.header.stamp);
      const double time_error = tf_stamp > 0.0 ? stamp.seconds() - tf_stamp : 0.0;
      if (std::fabs(time_error) > publish_tf_fallback_max_age) {
        RCLCPP_WARN_THROTTLE(
            node->get_logger(), *node->get_clock(), 5000,
            "Cannot compute %s -> %s at %.6f: nearest %s -> %s differs by %.3f ms (limit %.3f ms)",
            world_frame_id.c_str(), publish_frame_id.c_str(), stamp.seconds(), publish_frame_id.c_str(),
            body_frame_id.c_str(), time_error * 1e3, publish_tf_fallback_max_age * 1e3);
        return false;
      }
      RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                           "Exact %s -> %s TF is unavailable at %.6f; using nearest TF with %.3f ms offset",
                           publish_frame_id.c_str(), body_frame_id.c_str(), stamp.seconds(), time_error * 1e3);
    } catch (const tf2::TransformException& fallback_exception) {
      RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                           "Cannot compute %s -> %s at %.6f because %s -> %s is unavailable: %s",
                           world_frame_id.c_str(), publish_frame_id.c_str(), stamp.seconds(), publish_frame_id.c_str(),
                           body_frame_id.c_str(), fallback_exception.what());
      return false;
    }
  }

  tf2::Transform publish_to_body;
  tf2::fromMsg(publish_to_body_msg.transform, publish_to_body);
  world_to_publish = world_to_body * publish_to_body.inverse();
  return true;
}

void LIVMapper::fillPoseCovariance(const StatesGroup& state, const tf2::Transform& world_to_output,
                                   std::array<double, 36>& covariance) const {
  Eigen::Matrix<double, 6, 6> state_covariance = state.cov.block<6, 6>(0, 0);
  const tf2::Transform world_to_state = worldToStateTransform(state);
  const tf2::Transform state_to_output = world_to_state.inverse() * world_to_output;
  const Eigen::Matrix<double, 6, 6> output_covariance = fast_livo::frame_transforms::transformPoseCovariance(
      state_covariance, state.rot_end, state_to_output);
  for (size_t row = 0; row < 6; ++row) {
    for (size_t col = 0; col < 6; ++col) {
      covariance[row * 6 + col] = output_covariance(row, col);
    }
  }
}

bool LIVMapper::setBodyPose(geometry_msgs::msg::Pose& pose) {
  tf2::Transform world_to_body;
  if (!computeBodyTransform(worldToStateTransform(_state), world_to_body)) {
    return false;
  }
  pose.position.x = world_to_body.getOrigin().x();
  pose.position.y = world_to_body.getOrigin().y();
  pose.position.z = world_to_body.getOrigin().z();
  pose.orientation = tf2::toMsg(world_to_body.getRotation());
  return true;
}

void LIVMapper::publish_img_rgb(const image_transport::Publisher& pubImage, VIOManagerPtr vio_manager) {
  cv::Mat img_rgb = vio_manager->img_cp;
  cv_bridge::CvImage out_msg;
  out_msg.header.stamp = this->node->get_clock()->now();
  out_msg.encoding = sensor_msgs::image_encodings::BGR8;
  out_msg.image = img_rgb;
  pubImage.publish(out_msg.toImageMsg());
}

void LIVMapper::publish_frame_world(
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pubLaserCloudFullRes,
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pubLaserCloudIntensity,
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pubLaserCloudRGB, VIOManagerPtr vio_manager) {
  auto publish_frame_begin = std::chrono::steady_clock::now();
  // 检查世界坐标系下等待发布的点云是否为空，若为空则直接返回
  if (pcl_w_wait_pub->empty())
    return;

  const auto backend_stamp = CurrentBackendStamp();
  const double backend_stamp_sec = stamp2Sec(backend_stamp);

  sensor_msgs::msg::PointCloud2 intensity_msg;
  auto intensity_rosmsg_begin = std::chrono::steady_clock::now();
  if (pub_voxel_size > 0.0) {
    PointCloudXYZI filtered_cloud;
    pcl::VoxelGrid<PointType> vf;
    vf.setInputCloud(pcl_w_wait_pub);
    vf.setLeafSize(pub_voxel_size, pub_voxel_size, pub_voxel_size);
    vf.filter(filtered_cloud);
    pcl::toROSMsg(filtered_cloud, intensity_msg);
  } else {
    pcl::toROSMsg(*pcl_w_wait_pub, intensity_msg);
  }
  auto intensity_rosmsg_end = std::chrono::steady_clock::now();
  intensity_msg.header.stamp = backend_stamp;
  intensity_msg.header.frame_id = world_frame_id;
  static uint64_t intensity_pub_log_count = 0;
  static double last_intensity_pub_stamp = -1.0;
  if ((intensity_pub_log_count++ % 50) == 0) {
    const double dt = last_intensity_pub_stamp >= 0.0 ? backend_stamp_sec - last_intensity_pub_stamp : 0.0;
    LIV_TIMING_LOG(node->get_logger(), "[publish_intensity] stamp=%.6f dt=%.6f points=%zu width=%u is_dense=%d",
                backend_stamp_sec, dt, pcl_w_wait_pub->points.size(), intensity_msg.width,
                intensity_msg.is_dense ? 1 : 0);
  }
  last_intensity_pub_stamp = backend_stamp_sec;
  auto intensity_publish_begin = std::chrono::steady_clock::now();
  pubLaserCloudIntensity->publish(intensity_msg);
  auto intensity_publish_end = std::chrono::steady_clock::now();

  auto colorize_begin = std::chrono::steady_clock::now();
  auto colorize_current_frame = [&]() {
    PointCloudXYZRGB::Ptr rgb_cloud(new PointCloudXYZRGB());
    if (!img_en || !vio_manager || !vio_manager->new_frame_) {
      return rgb_cloud;
    }

    const size_t size = pcl_w_wait_pub->points.size();
    rgb_cloud->reserve(size);
    cv::Mat img_rgb = vio_manager->img_rgb;

    for (size_t i = 0; i < size; i++) {
      PointTypeRGB pointRGB;
      pointRGB.x = pcl_w_wait_pub->points[i].x;
      pointRGB.y = pcl_w_wait_pub->points[i].y;
      pointRGB.z = pcl_w_wait_pub->points[i].z;

      V3D p_w(pointRGB.x, pointRGB.y, pointRGB.z);
      V3D pf(vio_manager->new_frame_->w2f(p_w));
      if (pf[2] < 0)
        continue;

      V2D pc(vio_manager->new_frame_->w2c(p_w));
      if (!vio_manager->new_frame_->cam_->isInFrame(pc.cast<int>(), 3))
        continue;
      if (pf.norm() <= blind_rgb_points)
        continue;

      V3F pixel = vio_manager->getInterpolatedPixel(img_rgb, pc);
      pointRGB.r = pixel[2];
      pointRGB.g = pixel[1];
      pointRGB.b = pixel[0];
      rgb_cloud->push_back(pointRGB);
    }

    return rgb_cloud;
  };

  PointCloudXYZRGB::Ptr rgb_single_frame = colorize_current_frame();
  auto colorize_end = std::chrono::steady_clock::now();
  std::chrono::steady_clock::time_point rgb_rosmsg_begin = colorize_end;
  std::chrono::steady_clock::time_point rgb_rosmsg_end = colorize_end;
  std::chrono::steady_clock::time_point rgb_publish_begin = colorize_end;
  std::chrono::steady_clock::time_point rgb_publish_end = colorize_end;
  if (!rgb_single_frame->empty()) {
    sensor_msgs::msg::PointCloud2 rgb_msg;
    rgb_rosmsg_begin = std::chrono::steady_clock::now();
    pcl::toROSMsg(*rgb_single_frame, rgb_msg);
    rgb_rosmsg_end = std::chrono::steady_clock::now();
    rgb_msg.header.stamp = backend_stamp;
    rgb_msg.header.frame_id = world_frame_id;
    static uint64_t rgb_pub_log_count = 0;
    static double last_rgb_pub_stamp = -1.0;
    if ((rgb_pub_log_count++ % 100) == 0) {
      const double dt = last_rgb_pub_stamp >= 0.0 ? backend_stamp_sec - last_rgb_pub_stamp : 0.0;
      LIV_TIMING_LOG(node->get_logger(), "[publish_rgb] stamp=%.6f dt=%.6f points=%zu width=%u is_dense=%d",
                  backend_stamp_sec, dt, rgb_single_frame->points.size(), rgb_msg.width, rgb_msg.is_dense ? 1 : 0);
    }
    last_rgb_pub_stamp = backend_stamp_sec;
    rgb_publish_begin = std::chrono::steady_clock::now();
    pubLaserCloudRGB->publish(rgb_msg);
    rgb_publish_end = std::chrono::steady_clock::now();
  }

  // 创建一个新的RGB点云对象，用于存储带有RGB颜色信息的点。
  // 这一路保持原 /cloud_registered 兼容行为，仍受 pub_scan_num 累积逻辑控制。
  PointCloudXYZRGB::Ptr laserCloudWorldRGB(new PointCloudXYZRGB());

  // 检查是否启用了图像处理模式
  if (img_en) {
    // 实例计数器随 mapper 重建复位，控制发布频率。

    // 将当前帧世界坐标系下的点云累积到 pcl_wait_pub 中
    *pcl_wait_pub += *pcl_w_wait_pub;

    // 检查是否达到了设定的发布周期（pub_scan_num 帧发布一次）
    if (pub_num == pub_scan_num) {
      // 重置计数器，准备下一个周期
      pub_num = 1;

      // 获取累积点云中的总点数
      size_t size = pcl_wait_pub->points.size();
      cout << "current pointcloud size: " << size << endl;

      // 为RGB点云预留足够的空间，避免动态扩容
      laserCloudWorldRGB->reserve(size);

      // 获取当前帧的RGB图像（注：该行被注释的代码用于曝光时间补偿）
      // double inv_expo = _state.inv_expo_time;
      cv::Mat img_rgb = vio_manager->img_rgb;
      int out_bound, is_blind;
      out_bound = is_blind = 0;
      // 遍历累积的每一个点
      bool once = true;
      for (size_t i = 0; i < size; i++) {
        // 创建一个新的RGB点，初始化为当前点的XYZ坐标
        PointTypeRGB pointRGB;
        pointRGB.x = pcl_wait_pub->points[i].x;
        pointRGB.y = pcl_wait_pub->points[i].y;
        pointRGB.z = pcl_wait_pub->points[i].z;

        // 从点云中获取世界坐标系下的3D点坐标
        V3D p_w(pcl_wait_pub->points[i].x, pcl_wait_pub->points[i].y, pcl_wait_pub->points[i].z);

        // 将世界坐标转换到相机坐标系 (w2f: world to frame)
        V3D pf(vio_manager->new_frame_->w2f(p_w));

        // 检查点是否在相机前方（Z > 0），若在相机后方则跳过该点
        if (pf[2] < 0)
          continue;

        // 将世界坐标投影到图像平面坐标 (w2c: world to camera image)
        V2D pc(vio_manager->new_frame_->w2c(p_w));

        // 检查投影点是否在图像边界内（2D图像坐标范围），边界扩展为3像素
        if (vio_manager->new_frame_->cam_->isInFrame(pc.cast<int>(), 3))  // 100
        {
          // 使用双线性插值从图像中获取该像素的RGB颜色值
          V3F pixel = vio_manager->getInterpolatedPixel(img_rgb, pc);

          // 将图像的BGR通道（OpenCV默认格式）赋值到点的RGB颜色
          // 注意：pixel[2]是B通道的数据，对应R; pixel[1]对应G; pixel[0]对应B
          pointRGB.r = pixel[2];  // 红通道
          pointRGB.g = pixel[1];  // 绿通道
          pointRGB.b = pixel[0];  // 蓝通道

          // 检查点距离相机的距离是否超过盲区阈值 (blind_rgb_points)，防止过近点
          if (pf.norm() > blind_rgb_points) {
            laserCloudWorldRGB->push_back(pointRGB);
            is_blind++;
          }
        } else {
          // 如果点投影在图像边界外，则计数越界点
          out_bound++;
        }
        if (once) {
          once = false;
          cout << "first point: " << pointRGB.x << ", " << pointRGB.y << ", " << pointRGB.z << ", "
               << "color: " << (int) pointRGB.r << ", " << (int) pointRGB.g << ", " << (int) pointRGB.b
               << ", point to world: " << p_w.transpose() << ", point to frame: " << pf.transpose()
               << ", point to cam: " << pc.transpose() << endl;
        }
      }
      cout << "out_bound: " << out_bound << ", is_blind: " << is_blind << endl;
    } else {
      // 若未达到发布周期，计数器加1，继续累积点云
      pub_num++;
    }
  }

  /*** Publish Frame ***/
  sensor_msgs::msg::PointCloud2 laserCloudmsg;
  auto fullres_rosmsg_begin = std::chrono::steady_clock::now();
  if (img_en) {
    cout << "RGB pointcloud size: " << laserCloudWorldRGB->size() << endl;
    pcl::toROSMsg(*laserCloudWorldRGB, laserCloudmsg);
  } else {
    pcl::toROSMsg(*pcl_w_wait_pub, laserCloudmsg);
  }
  auto fullres_rosmsg_end = std::chrono::steady_clock::now();
  laserCloudmsg.header.stamp = backend_stamp;
  laserCloudmsg.header.frame_id = world_frame_id;
  auto fullres_publish_begin = std::chrono::steady_clock::now();
  pubLaserCloudFullRes->publish(laserCloudmsg);
  auto fullres_publish_end = std::chrono::steady_clock::now();

  /**************** save map ****************/
  /* 1. make sure you have enough memories
  /* 2. noted that pcd save will influence the real-time performences **/
  if (pcd_save_en) {
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));

    if (img_en) {
      *pcl_wait_save += *laserCloudWorldRGB;
    } else {
      *pcl_wait_save_intensity += *pcl_w_wait_pub;
    }
    scan_wait_num++;

    if ((pcl_wait_save->size() > 0 || pcl_wait_save_intensity->size() > 0) && pcd_save_interval > 0
        && scan_wait_num >= pcd_save_interval) {
      pcd_index++;
      string all_points_dir(string(string(ROOT_DIR) + "Log/PCD/") + to_string(pcd_index) + string(".pcd"));
      pcl::PCDWriter pcd_writer;
      if (pcd_save_en) {
        cout << "current scan saved to /PCD/" << all_points_dir << endl;
        if (img_en) {
          pcd_writer.writeBinary(all_points_dir,
                                 *pcl_wait_save);  // pcl::io::savePCDFileASCII(all_points_dir, *pcl_wait_save);
          PointCloudXYZRGB().swap(*pcl_wait_save);
        } else {
          pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_intensity);
          PointCloudXYZI().swap(*pcl_wait_save_intensity);
        }
        tf2::Transform world_to_body;
        if (computeBodyTransform(worldToStateTransform(_state), world_to_body)) {
          const tf2::Quaternion q = world_to_body.getRotation();
          fout_pcd_pos << world_to_body.getOrigin().x() << " " << world_to_body.getOrigin().y() << " "
                       << world_to_body.getOrigin().z() << " " << q.w() << " " << q.x() << " " << q.y() << " "
                       << q.z() << " " << endl;
        }
        scan_wait_num = 0;
      }
    }
  }
  if (laserCloudWorldRGB->size() > 0)
    PointCloudXYZI().swap(*pcl_wait_pub);
  PointCloudXYZI().swap(*pcl_w_wait_pub);

  LIV_TIMING_LOG(
      node->get_logger(),
      "[publish_frame_world] intensity_rosmsg: %.3f ms, intensity_publish: %.3f ms, colorize: %.3f ms, rgb_rosmsg: "
      "%.3f ms, rgb_publish: %.3f ms, fullres_rosmsg: %.3f ms, fullres_publish: %.3f ms, total: %.3f ms",
      ToMilliseconds(intensity_rosmsg_end - intensity_rosmsg_begin),
      ToMilliseconds(intensity_publish_end - intensity_publish_begin), ToMilliseconds(colorize_end - colorize_begin),
      ToMilliseconds(rgb_rosmsg_end - rgb_rosmsg_begin), ToMilliseconds(rgb_publish_end - rgb_publish_begin),
      ToMilliseconds(fullres_rosmsg_end - fullres_rosmsg_begin),
      ToMilliseconds(fullres_publish_end - fullres_publish_begin),
      ToMilliseconds(std::chrono::steady_clock::now() - publish_frame_begin));
}

void LIVMapper::publish_visual_sub_map(
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pubSubVisualMap) {
  PointCloudXYZI::Ptr laserCloudFullRes(visual_sub_map);
  int size = laserCloudFullRes->points.size();
  if (size == 0)
    return;
  PointCloudXYZI::Ptr sub_pcl_visual_map_pub(new PointCloudXYZI());
  *sub_pcl_visual_map_pub = *laserCloudFullRes;
  if (true) {
    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*sub_pcl_visual_map_pub, laserCloudmsg);
    laserCloudmsg.header.stamp = this->node->get_clock()->now();
    laserCloudmsg.header.frame_id = world_frame_id;
    pubSubVisualMap->publish(laserCloudmsg);
  }
}

void LIVMapper::publish_effect_world(
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pubLaserCloudEffect,
    const std::vector<PointToPlane>& ptpl_list) {
  int effect_feat_num = ptpl_list.size();
  PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(effect_feat_num, 1));
  for (int i = 0; i < effect_feat_num; i++) {
    laserCloudWorld->points[i].x = ptpl_list[i].point_w_[0];
    laserCloudWorld->points[i].y = ptpl_list[i].point_w_[1];
    laserCloudWorld->points[i].z = ptpl_list[i].point_w_[2];
  }
  sensor_msgs::msg::PointCloud2 laserCloudFullRes3;
  pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
  laserCloudFullRes3.header.stamp = this->node->get_clock()->now();
  laserCloudFullRes3.header.frame_id = world_frame_id;
  pubLaserCloudEffect->publish(laserCloudFullRes3);
}

void LIVMapper::publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr& pubOdomAftMapped) {
  const rclcpp::Time stamp = CurrentBackendStamp();
  const tf2::Transform world_to_state = worldToStateTransform(_state);

  tf2::Transform world_to_publish;
  if (!computePublishedTransform(world_to_state, stamp, world_to_publish)) {
    RCLCPP_WARN_THROTTLE(
        node->get_logger(), *node->get_clock(), 5000,
        "Cannot publish %s -> %s at %.6f because a required input TF is unavailable; skipping "
        "/aft_mapped_to_init%s",
        world_frame_id.c_str(), publishedChildFrame().c_str(), stamp.seconds(), pub_tf_en ? " and TF" : "");
    return;
  }

  odomAftMapped.header.frame_id = world_frame_id;
  odomAftMapped.child_frame_id = publishedChildFrame();
  odomAftMapped.header.stamp = stamp;
  const double odom_stamp_sec = stamp2Sec(odomAftMapped.header.stamp);
  odomAftMapped.pose.pose.position.x = world_to_publish.getOrigin().x();
  odomAftMapped.pose.pose.position.y = world_to_publish.getOrigin().y();
  odomAftMapped.pose.pose.position.z = world_to_publish.getOrigin().z();
  odomAftMapped.pose.pose.orientation = tf2::toMsg(world_to_publish.getRotation());

  // Wheel-odometry covariance is not present in TF, so this transforms the LIO covariance only.
  fillPoseCovariance(_state, world_to_publish, odomAftMapped.pose.covariance);

  // TF 广播由 debug.pub_tf_en 控制。tf_broadcaster 在初始化时构造一次，
  // 不能每帧 make_shared：那等于每帧新建并销毁一个 /tf publisher，代价约 1 ms 且会扰动 DDS discovery。
  if (pub_tf_en && tf_broadcaster) {
    tf_broadcaster->sendTransform(geometry_msgs::msg::TransformStamped(
        createTransformStamped(world_to_publish, odomAftMapped.header.stamp, world_frame_id, publishedChildFrame())));
  }
  static uint64_t odom_pub_log_count = 0;  static double last_odom_pub_stamp = -1.0;
  if ((odom_pub_log_count++ % 200) == 0) {
    const double dt = last_odom_pub_stamp >= 0.0 ? odom_stamp_sec - last_odom_pub_stamp : 0.0;
    LIV_TIMING_LOG(node->get_logger(), "[publish_odom] stamp=%.6f dt=%.6f frame=%s pos=(%.3f, %.3f, %.3f)",
                   odom_stamp_sec, dt, publishedChildFrame().c_str(), world_to_publish.getOrigin().x(),
                   world_to_publish.getOrigin().y(), world_to_publish.getOrigin().z());
  }
  last_odom_pub_stamp = odom_stamp_sec;
  pubOdomAftMapped->publish(odomAftMapped);
}

// 发布MAVLINK使用的位姿，主要是为了和MAVROS兼容，提供给飞控系统使用
void LIVMapper::publish_mavros(
    const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr& mavros_pose_publisher) {
  if (!setBodyPose(msg_body_pose.pose)) {
    return;
  }
  msg_body_pose.header.stamp = CurrentBackendStamp();
  msg_body_pose.header.frame_id = world_frame_id;
  mavros_pose_publisher->publish(msg_body_pose);
}

void LIVMapper::publish_path(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr& pubPath) {
  if (!pub_path_en)
    return;
  if (!setBodyPose(msg_body_pose.pose)) {
    return;
  }
  msg_body_pose.header.stamp = CurrentBackendStamp();
  msg_body_pose.header.frame_id = world_frame_id;
  path.poses.push_back(msg_body_pose);
  // 限制轨迹长度：nav_msgs::Path 每次发布都会全量序列化，不限长会导致发布耗时随运行时间线性增长
  if (path_max_size > 0 && static_cast<int>(path.poses.size()) > path_max_size) {
    const size_t erase_num = path.poses.size() - static_cast<size_t>(path_max_size);
    path.poses.erase(path.poses.begin(), path.poses.begin() + erase_num);
  }
  // 限制发布频率：轨迹只用于可视化，不需要每帧都发
  if ((path_pub_count++ % path_pub_interval) != 0)
    return;
  pubPath->publish(path);
}
