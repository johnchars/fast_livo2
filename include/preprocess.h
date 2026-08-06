/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef PREPROCESS_H_
#define PREPROCESS_H_

#include <pcl_conversions/pcl_conversions.h>

#include <livox_ros_driver2/msg/custom_msg.hpp>

#include "common_lib.h"

using namespace std;

#define IS_VALID(a) ((abs(a) > 1e8) ? true : false)

// 点的特征类型
enum LiDARFeature {
  Nor,         // 普通点
  Poss_Plane,  // 可能的平面点
  Real_Plane,  // 确认的平面点
  Edge_Jump,   // 深度跳变点,可能是边缘点法向量不易计算
  Edge_Plane,  // 边缘-平面交界点
  Wire,        // 线状结构点
  ZeroPoint    // 零距离/无效点
};

// 邻域方向
enum Surround {
  Prev,  // 前一个点
  Next   // 后一个点
};

// 跳变类型（相邻点间的距离/角度变化情况）
enum E_jump {
  Nr_nor,   // 正常，无跳变
  Nr_zero,  // 距离为零
  Nr_180,   // 角度约180°（背向）
  Nr_inf,   // 距离无穷大（超出量程）
  Nr_blind  // 盲区内（距离过近）
};

// 单个激光点的预处理中间状态
struct orgtype {
  double range;      // 点到激光雷达的水平距离
  double dista;      // 与相邻点的距离平方
  double angle[2];   // 与前/后邻点的夹角（[0]=Prev, [1]=Next）
  double intersect;  // 前后邻点方向向量的余弦值，用于判断是否近似共线
  E_jump edj[2];     // 前/后方向的跳变类型（[Prev], [Next]）
  LiDARFeature ftype; // 最终判定的特征类型
  orgtype() {
    range = 0;
    edj[Prev] = Nr_nor;  // 默认前后均无跳变
    edj[Next] = Nr_nor;
    ftype = Nor;         // 默认为普通点
    intersect = 2;       // 初始化为大于1的值，表示未计算（cos值域[-1,1]）
  }
};

/*** Velodyne ***/
namespace velodyne_ros {
  struct EIGEN_ALIGN16 Point {
    PCL_ADD_POINT4D;
    float intensity;
    float time;
    uint16_t ring;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}  // namespace velodyne_ros

POINT_CLOUD_REGISTER_POINT_STRUCT(velodyne_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity,
                                                                          intensity)(float, time, time)(uint16_t, ring,
                                                                                                        ring))
/****************/

/*** Ouster ***/
namespace ouster_ros {
  struct EIGEN_ALIGN16 Point {
    PCL_ADD_POINT4D;
    float intensity;
    std::uint32_t t;
    std::uint16_t reflectivity;
    uint8_t ring;
    std::uint16_t ambient;
    std::uint32_t range;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}  // namespace ouster_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(ouster_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(
                                      std::uint32_t, t, t)(std::uint16_t, reflectivity,
                                                           reflectivity)(std::uint8_t, ring,
                                                                         ring)(std::uint16_t, ambient,
                                                                               ambient)(std::uint32_t, range, range))
/****************/

/*** Hesai_XT32 ***/
namespace xt32_ros {
  struct EIGEN_ALIGN16 Point {
    PCL_ADD_POINT4D;
    float intensity;
    double timestamp;
    std::uint16_t ring;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}  // namespace xt32_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(xt32_ros::Point, (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(
                                                       double, timestamp, timestamp)(std::uint16_t, ring, ring))
/*****************/

/*** Hesai_Pandar128 ***/
namespace Pandar128_ros {
  struct EIGEN_ALIGN16 Point {
    PCL_ADD_POINT4D;
    float timestamp;
    uint8_t ring;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}  // namespace Pandar128_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(Pandar128_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, timestamp, timestamp))
/*****************/

/*** LIVOX_MID-360 ***/
namespace mid360_ros {
  struct EIGEN_ALIGN16 Point {
    PCL_ADD_POINT4D;
    float intensity;
    std::uint8_t tag;
    std::uint8_t line;
    double timestamp;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}  // namespace mid360_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(mid360_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(
                                      std::uint8_t, tag, tag)(std::uint8_t, line, line)(double, timestamp, timestamp))
/*****************/
class Preprocess {
 public:
  //   EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Preprocess();
  ~Preprocess();

  void process(const livox_ros_driver2::msg::CustomMsg::SharedPtr& msg, PointCloudXYZI::Ptr& pcl_out);
  void process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg, PointCloudXYZI::Ptr& pcl_out);
  void set(bool feat_en, int lid_type, double bld, int pfilt_num);

  // sensor_msgs::msg::PointCloud2::ConstSharedPtr pointcloud;
  PointCloudXYZI pl_full, pl_corn, pl_surf;  // pl_full: 全部点, pl_corn: 角点, pl_surf: 平面点
  PointCloudXYZI pl_buff[128];               // maximum 128 line lidar
  vector<orgtype> typess[128];               // maximum 128 line lidar
  int lidar_type, point_filter_num, N_SCANS;

  double blind, blind_sqr;
  bool feature_enabled, given_offset_time;
  bool verbose_timing_en = false;  // 是否输出每帧点数统计，由 debug.verbose_timing_en 控制
  std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>> pub_full;
  std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>> pub_surf;
  std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>> pub_corn;

 private:
  void avia_handler(const livox_ros_driver2::msg::CustomMsg::SharedPtr& msg);
  void oust64_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg);
  void velodyne_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg);
  void mid360_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg);
  void xt32_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg);
  void Pandar128_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg);
  void l515_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg);
  void give_feature(PointCloudXYZI& pl, vector<orgtype>& types);
  void pub_func(PointCloudXYZI& pl, const rclcpp::Time& ct);
  int plane_judge(const PointCloudXYZI& pl, vector<orgtype>& types, uint i, uint& i_nex, Eigen::Vector3d& curr_direct);
  bool small_plane(const PointCloudXYZI& pl, vector<orgtype>& types, uint i_cur, uint& i_nex,
                   Eigen::Vector3d& curr_direct);
  bool edge_jump_judge(const PointCloudXYZI& pl, vector<orgtype>& types, uint i, Surround nor_dir);

  int group_size;
  double disA, disB, inf_bound;
  double limit_maxmid, limit_midmin, limit_maxmin;
  double p2l_ratio;
  double jump_up_limit, jump_down_limit;
  double cos160;
  double edgea, edgeb;
  double smallp_intersect, smallp_ratio;
  double vx, vy, vz;
};
typedef std::shared_ptr<Preprocess> PreprocessPtr;

#endif  // PREPROCESS_H_