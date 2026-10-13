/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef LIV_MAPPER_H
#define LIV_MAPPER_H

#include <array>
#include <cv_bridge/cv_bridge.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <vikit/camera_loader.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <image_transport/image_transport.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "IMU_Processing.h"
#include "preprocess.h"
#include "vio.h"

class LIVMapper {
 public:
  LIVMapper(rclcpp::Node::SharedPtr& node, std::string node_name,
            const rclcpp::NodeOptions& options = rclcpp::NodeOptions(), bool initialize_output = true);
  ~LIVMapper();
  void initializeSubscribersAndPublishers(rclcpp::Node::SharedPtr& nh, image_transport::ImageTransport& it_);
  void initializeComponents(rclcpp::Node::SharedPtr& node);
  void initializeFiles();
  void run(rclcpp::Node::SharedPtr& node);
  void processOnce(bool spin_node = true);
  void gravityAlignment();
  void handleFirstFrame();
  void stateEstimationAndMapping();
  void handleVIO();
  void handleLIO();
  void savePCD();
  void processImu();

  bool sync_packages(LidarMeasureGroup& meas);
  void prop_imu_once(StatesGroup& imu_prop_state, const double dt, V3D acc_avr, V3D angvel_avr);
  void imu_prop_callback();
  void transformLidar(const Eigen::Matrix3d rot, const Eigen::Vector3d t, const PointCloudXYZI::Ptr& input_cloud,
                      PointCloudXYZI::Ptr& trans_cloud);
  void pointBodyToWorld(const PointType& pi, PointType& po);

  void RGBpointBodyToWorld(PointType const* const pi, PointType* const po);
  void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg);
  void livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr& msg_in);
  void imu_cbk(const sensor_msgs::msg::Imu::ConstSharedPtr& msg_in);
  void img_cbk(const sensor_msgs::msg::Image::ConstSharedPtr& msg_in);
  void publish_img_rgb(const image_transport::Publisher& pubImage, VIOManagerPtr vio_manager);
  void publish_frame_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pubLaserCloudFullRes,
                           const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pubLaserCloudIntensity,
                           const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pubLaserCloudRGB,
                           VIOManagerPtr vio_manager);
  void publish_visual_sub_map(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pubSubVisualMap);
  void publish_effect_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pubLaserCloudEffect,
                            const std::vector<PointToPlane>& ptpl_list);
  void publish_odometry(
      const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr& pmavros_pose_publisherubOdomAftMapped);
  void publish_mavros(const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr& mavros_pose_publisher);
  void publish_path(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr& pubPath);
  rclcpp::Time CurrentBackendStamp() const;
  tf2::Transform worldToStateTransform(const StatesGroup& state) const;
  bool resolveBodyToStateTransform(tf2::Transform& body_to_state);
  bool computeBodyTransform(const tf2::Transform& world_to_state, tf2::Transform& world_to_body);
  bool computePublishedTransform(const tf2::Transform& world_to_state, const rclcpp::Time& stamp,
                                 tf2::Transform& world_to_publish);
  void fillPoseCovariance(const StatesGroup& state, const tf2::Transform& world_to_output,
                          std::array<double, 36>& covariance) const;
  bool setBodyPose(geometry_msgs::msg::Pose& pose);
  void observeImuMessageFrame(const std::string& frame_id);
  void observeLidarMessageFrame(const std::string& frame_id);
  const std::string& publishedChildFrame() const;
  void readParameters(rclcpp::Node::SharedPtr& node);
  void logLoadedParameters() const;
  template <typename T>
  void pointBodyToWorld(const Eigen::Matrix<T, 3, 1>& pi, Eigen::Matrix<T, 3, 1>& po);
  template <typename T>
  Eigen::Matrix<T, 3, 1> pointBodyToWorld(const Eigen::Matrix<T, 3, 1>& pi);
  cv::Mat getImageFromMsg(const sensor_msgs::msg::Image::ConstSharedPtr& img_msg);

  std::mutex mtx_buffer, mtx_buffer_imu_prop;
  std::condition_variable sig_buffer;

  SLAM_MODE slam_mode_;

  string root_dir;
  string lid_topic, imu_topic, seq_name, img_topic;
  V3D extT;
  M3D extR;

  // TF 坐标系命名（REP-105）。FAST-LIVO2 的状态始终位于 IMU 原点，不等同于 body 或 LiDAR 原点。
  // world_frame_id  : 重力对齐后的里程计原点，点云与轨迹的 header.frame_id。
  // body_frame_id   : 对外发布的机器人机体 frame。
  // state_frame_id  : 滤波器状态对应的 IMU frame；为空时仅为兼容旧配置，按 body 处理并报警。
  // lidar_frame_id  : LiDAR 在 TF 树中的 frame。若没有 body -> state 直连 TF，则结合 LiDAR-IMU 外参推导。
  // publish_frame_id: 可选输出 child frame。非空时查询 publish_frame_id -> body_frame_id，
  //                   将 world -> body 换算为 world -> publish 后发布。
  string world_frame_id;
  string body_frame_id;
  string state_frame_id;
  string lidar_frame_id;
  string publish_frame_id;
  string detected_imu_message_frame_id;
  string detected_lidar_message_frame_id;
  tf2::Transform body_to_state_transform;
  bool body_to_state_resolved = false;
  double publish_tf_lookup_timeout = 0.0;
  double publish_tf_fallback_max_age = 0.02;

  int feats_down_size = 0, max_iterations = 0;

  double res_mean_last = 0.05;
  double gyr_cov = 0, acc_cov = 0, inv_expo_cov = 0;
  double b_gyr_cov = 0, b_acc_cov = 0;
  double blind_rgb_points = 0.0;
  double last_timestamp_lidar = -1.0, last_timestamp_imu = -1.0, last_timestamp_img = -1.0;
  double filter_size_surf_min = 0;
  double filter_size_pcd = 0;
  double pub_voxel_size = 0;
  double _first_lidar_time = 0.0;
  double match_time = 0, solve_time = 0, solve_const_H_time = 0;

  bool lidar_map_inited = false, pcd_save_en = false, pub_effect_point_en = false, pose_output_en = false,
       ros_driver_fix_en = false;
  int pcd_save_interval = -1, pcd_index = 0;
  int pub_scan_num = 1;

  // 轨迹（/path）发布配置：path.poses 会随运行时间无限增长，
  // 每帧全量序列化的开销与已运行时长成正比，因此需要限长 + 限频。
  bool pub_path_en = true;    // 是否发布 /path
  int path_max_size = 2000;   // path 中保留的最大位姿数，<=0 表示不限制
  int path_pub_interval = 1;  // 每隔多少帧发布一次 /path，<=1 表示每帧都发
  int path_pub_count = 0;     // /path 发布计数器

  // 调试配置
  bool pub_tf_en = true;             // 是否广播 world_frame_id -> publishedChildFrame() 的 TF
  bool verbose_timing_en = false;    // 是否输出每帧的耗时统计日志（高频，仅调试用）
  bool dump_state_log_en = false;    // 是否逐帧写 mat_pre.txt / mat_out.txt 状态日志（每帧刷盘）

  StatesGroup imu_propagate, latest_ekf_state;

  bool new_imu = false, state_update_flg = false, imu_prop_enable = true, ekf_finish_once = false;
  deque<sensor_msgs::msg::Imu> prop_imu_buffer;
  sensor_msgs::msg::Imu newest_imu;
  double latest_ekf_time;
  nav_msgs::msg::Odometry imu_prop_odom;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubImuPropOdom;
  double imu_time_offset = 0.0;
  double lidar_time_offset = 0.0;

  bool gravity_align_en = false, gravity_align_finished = false;

  bool sync_jump_flag = false;

  bool lidar_pushed = false, imu_en, gravity_est_en, flg_reset = false, ba_bg_est_en = true;
  bool dense_map_en = false;
  int img_en = 1, imu_int_frame = 3;
  bool normal_en = true;
  bool exposure_estimate_en = false;
  double exposure_time_init = 0.0;
  bool inverse_composition_en = false;
  bool raycast_en = false;
  int lidar_en = 1;
  bool is_first_frame = false;
  int grid_size, patch_size, grid_n_width, grid_n_height, patch_pyrimid_level;
  int outlier_threshold;
  double plot_time;
  int frame_cnt;
  double img_time_offset = 0.0;
  deque<PointCloudXYZI::Ptr> lid_raw_data_buffer;
  deque<double> lid_header_time_buffer;
  deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_buffer;
  deque<cv::Mat> img_buffer;
  deque<double> img_time_buffer;
  vector<pointWithVar> _pv_list;
  vector<double> extrinT;
  vector<double> extrinR;
  vector<double> cameraextrinT;
  vector<double> cameraextrinR;
  int IMG_POINT_COV;

  PointCloudXYZI::Ptr visual_sub_map;
  PointCloudXYZI::Ptr feats_undistort;
  PointCloudXYZI::Ptr feats_down_body;
  PointCloudXYZI::Ptr feats_down_world;
  PointCloudXYZI::Ptr pcl_w_wait_pub;  // 新增的世界坐标下未发布点云
  PointCloudXYZI::Ptr pcl_wait_pub;
  PointCloudXYZRGB::Ptr pcl_wait_save;
  PointCloudXYZI::Ptr pcl_wait_save_intensity;

  ofstream fout_pre, fout_out, fout_pcd_pos, fout_points;

  pcl::VoxelGrid<PointType> downSizeFilterSurf;

  V3D euler_cur;

  LidarMeasureGroup LidarMeasures;
  StatesGroup _state;
  StatesGroup state_propagat;

  nav_msgs::msg::Path path;
  nav_msgs::msg::Odometry odomAftMapped;
  geometry_msgs::msg::PoseStamped msg_body_pose;

  PreprocessPtr p_pre;
  ImuProcessPtr p_imu;
  VoxelMapManagerPtr voxelmap_manager;
  VIOManagerPtr vio_manager;

  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr plane_pub;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr voxel_pub;
  std::shared_ptr<rclcpp::SubscriptionBase> sub_pcl;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_img;
  // Compressed image subscriber
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr sub_img_compressed;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFullRes;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudIntensity;  // 发布强度点云
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudRGB;        // 发布RGB点云
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pubNormal;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubSubVisualMap;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudEffect;
  // rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudMap;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath;
  // rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudDyn;
  // rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudDynRmed;
  // rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudDynDbg;
  image_transport::Publisher pubImage;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr mavros_pose_publisher;
  // TF 广播器只在初始化时构造一次，切勿在每帧回调中重建：
  // TransformBroadcaster 的构造会新建一个 /tf publisher，反复创建销毁会触发 DDS discovery。
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener;
  rclcpp::TimerBase::SharedPtr imu_prop_timer;
  rclcpp::Node::SharedPtr node;

  // Per-instance state must reset when the manager replaces this mapper.
  bool pos_opend = false;
  double last_t_from_lidar_end_time = 0;
  int pub_num = 1;
  int scan_wait_num = 0;
  int frame_num = 0;
  double aver_time_consu = 0;
  double aver_time_icp = 0;
  double aver_time_map_inre = 0;
  bool colmap_output_en = false;
  bool enable_image_processing = false;
  // JPEG decoding callback function
  void jpeg_callback(const sensor_msgs::msg::CompressedImage::SharedPtr msg);
};

#endif
