/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef COMMON_LIB_H
#define COMMON_LIB_H

#include <tf2_ros/transform_broadcaster.h>
#include <utils/color.h>
#include <utils/so3_math.h>
#include <utils/types.h>
#include <utils/utils.h>
#include <opencv2/opencv.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sophus/se3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>

using namespace std;
// using namespace Eigen;   // avoid cmake error: reference to ‘Matrix’ is ambiguous
using namespace Sophus;

#define print_line std::cout << __FILE__ << ", " << __LINE__ << std::endl;
#define G_m_s2 (9.81)   // Gravaty const in GuangDong/China
#define DIM_STATE (19)  // Dimension of states (Let Dim(SO(3)) = 3)
#define INIT_COV (0.01)
#define SIZE_LARGE (500)
#define SIZE_SMALL (100)
#define VEC_FROM_ARRAY(v) v[0], v[1], v[2]
#define MAT_FROM_ARRAY(v) v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]
#define DEBUG_FILE_DIR(name) (string(string(ROOT_DIR) + "Log/" + name))

enum LID_TYPE { AVIA = 1, VELO16 = 2, OUST64 = 3, L515 = 4, XT32 = 5, PANDAR128 = 6, MID360 = 7 };
enum SLAM_MODE { ONLY_LO = 0, ONLY_LIO = 1, LIVO = 2 };
enum EKF_STATE { WAIT = 0, VIO = 1, LIO = 2, LO = 3 };

// 包含图像和一组imu测量数据
struct MeasureGroup {
  double vio_time;
  double lio_time;
  deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu;
  cv::Mat img;
  MeasureGroup() {
    vio_time = 0.0;
    lio_time = 0.0;
  };
};

struct LidarMeasureGroup {
  double lidar_frame_beg_time;
  double lidar_frame_end_time;
  double last_lio_update_time;
  PointCloudXYZI::Ptr lidar;
  PointCloudXYZI::Ptr pcl_proc_cur;
  PointCloudXYZI::Ptr pcl_proc_next;
  // imu和image测量数据，每次LIO或VIO更新时，都会把对应时间戳的imu和image数据放入measures中，供后续处理函数调用
  deque<struct MeasureGroup> measures;
  EKF_STATE lio_vio_flg;
  int lidar_scan_index_now;

  LidarMeasureGroup() {
    lidar_frame_beg_time = -0.0;
    lidar_frame_end_time = 0.0;
    last_lio_update_time = -1.0;
    lio_vio_flg = WAIT;
    this->lidar.reset(new PointCloudXYZI());
    this->pcl_proc_cur.reset(new PointCloudXYZI());
    this->pcl_proc_next.reset(new PointCloudXYZI());
    this->measures.clear();
    lidar_scan_index_now = 0;
    last_lio_update_time = -1.0;
  };
};

/* 携带不确定性信息的点，用于 LIO 的体素地图 EKF 更新。
  每个 LiDAR 点在预处理后被转换为此结构，同时保存三个坐标系下的坐标、
  各阶段协方差矩阵、叉积矩阵和局部平面法向量，供残差计算和 Jacobian 推导使用。
*/

typedef struct pointWithVar {
  Eigen::Vector3d point_b;  // 点在 LiDAR 本体坐标系下的坐标（原始测量坐标系）
  Eigen::Vector3d point_i;  // 点在 IMU 本体坐标系下的坐标（经外参 T_il 变换后）
  Eigen::Vector3d point_w;  // 点在世界坐标系下的坐标（经当前状态 T_wi 变换后）

  // 点位置的纯几何/测量协方差（3×3），不含状态估计误差的贡献。
  // 在 EKF 迭代中可复用，避免每次重新计算测量噪声部分。
  Eigen::Matrix3d var_nostate;

  // 点在 IMU 本体坐标系下的协方差（3×3）。
  // 由 LiDAR 测距噪声经外参传播得到，是 var_nostate 的中间量。
  Eigen::Matrix3d body_var;

  // 点在世界坐标系下的完整协方差（3×3）。
  // 由 body_var 经当前旋转状态传播得到，用于构造 EKF 观测噪声矩阵 R。
  Eigen::Matrix3d var;

  // 点坐标 point_i 的反对称叉积矩阵（skew-symmetric matrix，3×3）。
  // 用于计算旋转 Jacobian：d(R·p)/d(δθ) = -R·[p]×，避免重复构造。
  Eigen::Matrix3d point_crossmat;

  // 该点所在体素平面的单位法向量（世界坐标系），由体素内点集 PCA 估计。
  // 点到平面残差 r = n^T · (point_w - p_map) 依赖此向量。
  Eigen::Vector3d normal;

  pointWithVar() {
    var_nostate = Eigen::Matrix3d::Zero();
    var = Eigen::Matrix3d::Zero();
    body_var = Eigen::Matrix3d::Zero();
    point_crossmat = Eigen::Matrix3d::Zero();
    point_b = Eigen::Vector3d::Zero();
    point_i = Eigen::Vector3d::Zero();
    point_w = Eigen::Vector3d::Zero();
    normal = Eigen::Vector3d::Zero();
  };
} pointWithVar;

struct StatesGroup {
  StatesGroup() {
    this->rot_end = M3D::Identity();
    this->pos_end = V3D::Zero();
    this->vel_end = V3D::Zero();
    this->bias_g = V3D::Zero();
    this->bias_a = V3D::Zero();
    this->gravity = V3D::Zero();
    this->inv_expo_time = 1.0;
    this->cov = MD(DIM_STATE, DIM_STATE)::Identity() * INIT_COV;
    this->cov(6, 6) = 0.00001;
    this->cov.block<9, 9>(10, 10) = MD(9, 9)::Identity() * 0.00001;
  };

  StatesGroup(const StatesGroup& b) {
    this->rot_end = b.rot_end;
    this->pos_end = b.pos_end;
    this->vel_end = b.vel_end;
    this->bias_g = b.bias_g;
    this->bias_a = b.bias_a;
    this->gravity = b.gravity;
    this->inv_expo_time = b.inv_expo_time;
    this->cov = b.cov;
  };

  StatesGroup& operator=(const StatesGroup& b) {
    this->rot_end = b.rot_end;
    this->pos_end = b.pos_end;
    this->vel_end = b.vel_end;
    this->bias_g = b.bias_g;
    this->bias_a = b.bias_a;
    this->gravity = b.gravity;
    this->inv_expo_time = b.inv_expo_time;
    this->cov = b.cov;
    return *this;
  };

  StatesGroup operator+(const Matrix<double, DIM_STATE, 1>& state_add) {
    StatesGroup a;
    a.rot_end = this->rot_end * Exp(state_add(0, 0), state_add(1, 0), state_add(2, 0));
    a.pos_end = this->pos_end + state_add.block<3, 1>(3, 0);
    a.inv_expo_time = this->inv_expo_time + state_add(6, 0);
    a.vel_end = this->vel_end + state_add.block<3, 1>(7, 0);
    a.bias_g = this->bias_g + state_add.block<3, 1>(10, 0);
    a.bias_a = this->bias_a + state_add.block<3, 1>(13, 0);
    a.gravity = this->gravity + state_add.block<3, 1>(16, 0);

    a.cov = this->cov;
    return a;
  };

  StatesGroup& operator+=(const Matrix<double, DIM_STATE, 1>& state_add) {
    this->rot_end = this->rot_end * Exp(state_add(0, 0), state_add(1, 0), state_add(2, 0));
    this->pos_end += state_add.block<3, 1>(3, 0);
    this->inv_expo_time += state_add(6, 0);
    this->vel_end += state_add.block<3, 1>(7, 0);
    this->bias_g += state_add.block<3, 1>(10, 0);
    this->bias_a += state_add.block<3, 1>(13, 0);
    this->gravity += state_add.block<3, 1>(16, 0);
    return *this;
  };

  Matrix<double, DIM_STATE, 1> operator-(const StatesGroup& b) {
    Matrix<double, DIM_STATE, 1> a;
    M3D rotd(b.rot_end.transpose() * this->rot_end);
    a.block<3, 1>(0, 0) = Log(rotd);
    a.block<3, 1>(3, 0) = this->pos_end - b.pos_end;
    a(6, 0) = this->inv_expo_time - b.inv_expo_time;
    a.block<3, 1>(7, 0) = this->vel_end - b.vel_end;
    a.block<3, 1>(10, 0) = this->bias_g - b.bias_g;
    a.block<3, 1>(13, 0) = this->bias_a - b.bias_a;
    a.block<3, 1>(16, 0) = this->gravity - b.gravity;
    return a;
  };

  void resetpose() {
    this->rot_end = M3D::Identity();
    this->pos_end = V3D::Zero();
    this->vel_end = V3D::Zero();
  }

  M3D rot_end;                               // the estimated attitude (rotation matrix) at the end lidar point
  V3D pos_end;                               // the estimated position at the end lidar point (world frame)
  V3D vel_end;                               // the estimated velocity at the end lidar point (world frame)
  double inv_expo_time;                      // the estimated inverse exposure time (no scale)
  V3D bias_g;                                // gyroscope bias
  V3D bias_a;                                // accelerator bias
  V3D gravity;                               // the estimated gravity acceleration
  Matrix<double, DIM_STATE, DIM_STATE> cov;  // states covariance
};

template <typename T>
auto set_pose6d(const double t, const Matrix<T, 3, 1>& a, const Matrix<T, 3, 1>& g, const Matrix<T, 3, 1>& v,
                const Matrix<T, 3, 1>& p, const Matrix<T, 3, 3>& R) {
  Pose6D rot_kp;
  rot_kp.offset_time = t;
  for (int i = 0; i < 3; i++) {
    rot_kp.acc[i] = a(i);
    rot_kp.gyr[i] = g(i);
    rot_kp.vel[i] = v(i);
    rot_kp.pos[i] = p(i);
    for (int j = 0; j < 3; j++)
      rot_kp.rot[i * 3 + j] = R(i, j);
  }
  // Map<M3D>(rot_kp.rot, 3,3) = R;
  return move(rot_kp);
}

#endif