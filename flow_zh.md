# FAST-LIVO2 (ROS2 Humble) 程序流程详解

> 本文档基于 `src/fast_livo2` 当前 `humble` 分支梳理，覆盖从节点启动到 EKF 估计、地图维护与发布的完整链路。所有引用使用 `文件:行号` 格式。

## 1. 整体架构

```
┌─────────────────────────────────────────────────────────────────┐
│                      fastlivo_mapping (单节点)                   │
│  src/main.cpp:3                                                 │
│   ├─ rclcpp::init                                               │
│   ├─ LIVMapper(node, "laserMapping", options)                   │
│   ├─ initializeSubscribersAndPublishers(...)                    │
│   └─ run(node)  ── 自旋 + 主循环                                  │
└─────────────────────────────────────────────────────────────────┘

         ── 数据流 ──────────────────────────────────────────────
ROS topics                                              发布
─────────                                              ────
/livox/lidar (CustomMsg / PointCloud2)                  /aft_mapped_to_init
/livox/imu  (sensor_msgs/Imu)            ┌──────────┐   /path
/left_camera/image (raw 或 Compressed)   │ LIVMapper│   /cloud_registered (RGB)
                ──►── 各回调入缓冲队列 ─►│ run loop │──►/cloud_effected
                                         │ EKF 主流程│   /planes /voxels
                                         └──────────┘   /rgb_img
                                                        /LIVO2/imu_propagate
                                                        /mavros/vision_pose/pose
                                                        tf: camera_init → aft_mapped
```

构成主循环的两个核心模块：

- **LIO**：`VoxelMapManager`（`include/voxel_map.h`、`src/voxel_map.cpp`），基于自适应体素+八叉树+平面拟合的 LiDAR 残差 EKF。
- **VIO**：`VIOManager`（`include/vio.h`、`src/vio.cpp`），稀疏直接法（patch 光度残差）EKF；通过 vikit 加载相机模型。

辅助模块：

- `Preprocess`（`preprocess.cpp`）：根据 `lidar_type` 分发到不同雷达解析函数，把原始消息变为 `PointCloudXYZI`，并把每点 `curvature` 字段填为"相对扫描首点的偏移毫秒"。
- `ImuProcess`（`IMU_Processing.cpp`）：IMU 初始化、前向积分、点云去畸变。
- `LIVMapper`（`LIVMapper.cpp`）：所有 ROS plumbing、状态机、数据切分、发布。

状态向量与模式枚举位于 `include/common_lib.h:33-43`：

```text
DIM_STATE = 19
SLAM_MODE = { ONLY_LO, ONLY_LIO, LIVO }
EKF_STATE = { WAIT, VIO, LIO, LO }
```

## 2. 启动阶段

### 2.1 入口

`src/main.cpp:3-15`

```cpp
rclcpp::init(argc, argv);
rclcpp::NodeOptions options;
options.allow_undeclared_parameters(true);
options.automatically_declare_parameters_from_overrides(true);
rclcpp::Node::SharedPtr nh;
image_transport::ImageTransport it_(nh);
LIVMapper mapper(nh, "laserMapping", options);
mapper.initializeSubscribersAndPublishers(nh, it_);
mapper.run(nh);
```

注意：传入的 `nh` 在构造 `LIVMapper` 时未被赋值；`LIVMapper` 在内部用 `node_name + options` 自建一个 `rclcpp::Node`（`LIVMapper.cpp:20`），后续所有订阅、发布、参数操作均挂在 `this->node` 上。

### 2.2 `LIVMapper` 构造

`LIVMapper.cpp:19-48`

1. 默认构造各点云容器与子模块指针（`p_pre`、`p_imu`、`vio_manager`、`voxelmap_manager`）。
2. `readParameters(this->node)`：声明并读取 `common`、`vio`、`imu`、`preprocess`、`pcd_save`、`extrin_calib`、`time_offset`、`uav`、`evo`、`debug`、`publish` 全部参数（`LIVMapper.cpp:52-179`）。
3. `loadVoxelConfig(...)`：读取 `mapping`、`noise_model`、`local_map`、`visualization` 这些 LIO 专属参数到 `VoxelMapConfig`。
4. `initializeFiles()`：根据开关创建/清空 `Log/PCD`、`Log/Colmap/{images,sparse/0}`，打开 `mat_pre.txt`、`mat_out.txt` 调试日志（`LIVMapper.cpp:237-292`）。
5. `initializeComponents(...)`（`LIVMapper.cpp:181-235`）：
   - 写入 LiDAR↔IMU 外参 `extT/extR`，同步给 `voxelmap_manager`。
   - 调 `vk::camera_loader::loadFromRosNs(node, "camera", vio_manager->cam)` 注入 vikit 相机模型；失败直接 `throw`。
   - 配置 `vio_manager`（grid、patch、外参、协方差、迭代次数）并 `initializeVIO()`。
   - 配置 `p_imu`（陀螺/加速度协方差、bias 协方差、初始化帧数等）。
   - 根据布尔开关关闭对应估计：`disable_imu / disable_gravity_est / disable_bias_est / disable_exposure_est`。
   - 决定运行模式：`slam_mode_ = (img_en && lidar_en) ? LIVO : imu_en ? ONLY_LIO : ONLY_LO;`

### 2.3 订阅与发布

`LIVMapper.cpp:294-332`

- LiDAR：当 `lidar_type == AVIA` 时订阅 `livox_ros_driver2::msg::CustomMsg`（回调 `livox_pcl_cbk`），否则订阅 `sensor_msgs::msg::PointCloud2`（回调 `standard_pcl_cbk`）。
- IMU：`sensor_msgs::msg::Imu`，QoS 队列长度 500。
- 图像：根据 `enable_image_processing`，二选一订阅 `Image` 原始图（`img_cbk`）或 `CompressedImage`（`jpeg_callback`）。
- 发布器：
  - `/cloud_registered` 当前帧世界坐标点云（VIO 模式带 RGB）；
  - `/cloud_visual_sub_map_before` 视觉子图；
  - `/cloud_effected` LIO 有效残差点；
  - `/aft_mapped_to_init` 里程计 + tf；`/path`；`/mavros/vision_pose/pose`；
  - `/planes`、`/voxels`、`/visualization_marker` 平面与体素可视化；
  - `/rgb_img` VIO 渲染图；`/LIVO2/imu_propagate` IMU 速率里程计。
- 定时器 `imu_prop_timer`：每 4 ms 调用 `imu_prop_callback()`，独立线程外推高频里程计。

## 3. 传感器回调（生产者）

所有回调都使用 `mtx_buffer` + `sig_buffer` 串行写入对应缓冲。

### 3.1 LiDAR：`livox_pcl_cbk` / `standard_pcl_cbk`

`LIVMapper.cpp:822-888`

- 校验 `lidar_en`；如时间戳回退则清空 `lid_raw_data_buffer`。
- `p_pre->process(msg, ptr)` 调用 `Preprocess`：根据 `lidar_type` 跳转到 `avia_handler / mid360_handler / oust64_handler / velodyne_handler / xt32_handler / Pandar128_handler / l515_handler`，输出 `PointCloudXYZI`（`PointXYZINormal`），其中 `curvature = 该点相对扫描首点的偏移 ms`。
- 入队列 `lid_raw_data_buffer / lid_header_time_buffer`，更新 `last_timestamp_lidar`。
- Livox 路径还会在 IMU 与 LiDAR 时间偏移 > 1s 时打印自动同步提示（不写回 offset）。

### 3.2 IMU：`imu_cbk`

`LIVMapper.cpp:890-946`

1. 必须在收到第一帧 LiDAR 后才会接收 IMU。
2. 应用 `imu_time_offset` 修正时间戳；可选 `ros_driver_fix_en` 把 IMU 时间四舍五入到 LiDAR 时间附近以修复某些驱动的整秒漂移。
3. 时间回退或跳变 > 0.2s 直接丢弃。
4. 入 `imu_buffer`；同时若 `imu_prop_enable`，再写入 `prop_imu_buffer`、`newest_imu`，并置 `new_imu = true`，供 `imu_prop_callback` 使用（受 `mtx_buffer_imu_prop` 保护）。

### 3.3 图像：`img_cbk` / `jpeg_callback`

`LIVMapper.cpp:955-1012` / `334-374`

- 应用 `img_time_offset`，丢弃重复（< 1ms）、回退、间隔 < 20ms（即 ≤ 50Hz 节流）的帧。
- 必须在第一帧 LiDAR 之后才会入队。
- 解码为 `cv::Mat`（BGR8 或 JPEG 解码），写入 `img_buffer / img_time_buffer`。

## 4. 主循环 `LIVMapper::run`

`LIVMapper.cpp:673-690`

```cpp
rclcpp::Rate rate(1000);
while (rclcpp::ok()) {
  rclcpp::spin_some(this->node);          // 拉取所有回调（生产者侧）
  if (!sync_packages(LidarMeasures)) {    // 切包/打包失败则休眠 1ms
    rate.sleep(); continue;
  }
  handleFirstFrame();                     // 标记 _first_lidar_time，仅一次
  processImu();                           // 前向积分 + 去畸变 + 重力对齐
  stateEstimationAndMapping();            // 根据 lio_vio_flg 跳 VIO 或 LIO
}
savePCD();                                // 退出时落盘 PCD/Colmap
```

主循环是**单线程**消费者：所有 EKF 计算在这里进行，唯一的并发线程是 `imu_prop_timer` 触发的高频外推。

## 5. 数据切分 `sync_packages`

`LIVMapper.cpp:1014-1242`，按运行模式生成下一次需要处理的 `LidarMeasureGroup`，并通过 `meas.lio_vio_flg` 告知 `stateEstimationAndMapping` 当前要做 VIO 还是 LIO。

### 5.1 三个模式公共门控

任一启用的传感器队列为空，立即返回 `false`：

```text
lidar_en && lid_raw_data_buffer.empty()  ── return false
img_en   && img_buffer.empty()           ── return false
imu_en   && imu_buffer.empty()           ── return false
```

### 5.2 `ONLY_LIO`（无图像）

1. 第一次进入用 `lid_header_time_buffer.front()` 初始化 `last_lio_update_time`。
2. 构造一帧 LiDAR：`meas.lidar = front`、`lidar_frame_beg_time = front_header_time`、`lidar_frame_end_time = beg_time + last_point.curvature/1000`，标记 `lidar_pushed = true`。
3. 必须等 `last_timestamp_imu >= lidar_frame_end_time` 才能继续，确保 IMU 覆盖完整扫描。
4. 把所有时间戳 ≤ `lidar_frame_end_time` 的 IMU 出队到 `m.imu`。
5. `lio_vio_flg = LIO`，返回。

### 5.3 `LIVO`（最复杂的状态机）

`meas.lio_vio_flg` 在 `WAIT/VIO ↔ LIO ↔ VIO` 之间切换：

#### 5.3.1 上次为 `WAIT` 或 `VIO`：本次走 LIO

`LIVMapper.cpp:1080-1169`

1. `img_capture_time = img_time_buffer.front() + exposure_time_init`。
2. 若图像时间太老（< `last_lio_update_time`）就丢一帧。若图像比最新 LiDAR/IMU 还新则等待。
3. 构造 `MeasureGroup m`：`m.lio_time = img_capture_time`，并把 `(last_lio_update_time, img_capture_time]` 区间内的所有 IMU 出队到 `m.imu`。
4. 关键：把 `pcl_proc_next` 滚到 `pcl_proc_cur`，然后从 LiDAR 队列里把 `header_time ≤ img_capture_time` 的所有原始扫描合并：
   - 对每个点判断 `curvature < max_offs_time_ms`（即在 `img_capture_time` 之前命中），命中的点偏移调整为相对 `last_lio_update_time` 的 ms 数，加入 `pcl_proc_cur`；
   - 否则视为下一个区间的点，加入 `pcl_proc_next`，等下一次 LIO 处理。
5. `lio_vio_flg = LIO` 返回。

> 这一步把 LiDAR 扫描"切片"到当前图像时刻 `img_capture_time`，确保 LIO 处理的是 `(last_lio_update_time, img_capture_time]` 区间的点。

#### 5.3.2 上次为 `LIO`：本次走 VIO

`LIVMapper.cpp:1171-1200`

1. `lio_vio_flg = VIO`，清空 `meas.measures`，重新塞入一个 `MeasureGroup`：`vio_time = img_capture_time`、`lio_time = last_lio_update_time`、`img = img_buffer.front()`。
2. `img_buffer / img_time_buffer` pop 一帧；`lidar_pushed = false`（下一轮 LIO 重新切包）。

效果：LIO 与 VIO 两次更新的时间戳对齐到同一个 `img_capture_time`，LIO 先 / VIO 后。

### 5.4 `ONLY_LO`（无 IMU 无图像）

`LIVMapper.cpp:1211-1234`，逻辑与 `ONLY_LIO` 类似但不消费 IMU。

## 6. `processImu`

`LIVMapper.cpp:401-419`

1. `p_imu->Process2(LidarMeasures, _state, feats_undistort)`：
   - 第一次会用前 `imu_int_frame` 帧 IMU 估计静止初始陀螺/加速度均值与初始姿态（`IMU_init`），完成后置 `imu_need_init = false`。
   - 之后用本帧 `m.imu` 做前向积分（`UndistortPcl`）：
     - 输出去畸变后的点云到 `feats_undistort`（`PointXYZINormal`，body 系，时间到 `last_lio_update_time`）；
     - 把 `_state` 推进到 `last_lio_update_time`，预测协方差 `cov`；
     - 按段记录 `IMUpose`（用于 backward propagation 去畸变）。
   - `imu_en = false` 时退化为 `Forward_without_imu`：仅用匀速假设推进。
2. 若 `gravity_align_en` 且尚未对齐，调 `gravityAlignment()`：用当前 `_state.gravity` 与 `(0,0,-1)` 求 `G_q_I0`，把 `pos_end / rot_end / vel_end / gravity` 一次性整体旋到 G 系，使输出 z 轴朝上（`LIVMapper.cpp:385-399`）。
3. 把传播后的状态拷贝到 `state_propagat`、`voxelmap_manager->state_`、`voxelmap_manager->feats_undistort_`，供 LIO/VIO 迭代使用。

## 7. `stateEstimationAndMapping`

`LIVMapper.cpp:421-431`

按 `LidarMeasures.lio_vio_flg` 分支：

| flg          | 动作         |
|--------------|--------------|
| `VIO`        | `handleVIO()`|
| `LIO` / `LO` | `handleLIO()`|

### 7.1 LIO：`handleLIO`

`LIVMapper.cpp:485-631`

1. 写 `mat_pre.txt` 调试行；空点云直接返回。
2. `downSizeFilterSurf` 体素降采样 `feats_undistort → feats_down_body`，记录 `feats_down_size`，并把 body 系点云用当前 `_state` 转到世界系到 `feats_down_world`。
3. 第一次 LIO 调用 `voxelmap_manager->BuildVoxelMap()` 用首帧点云种植八叉树体素地图。
4. **核心**：`voxelmap_manager->StateEstimation(state_propagat)`：迭代 EKF（`max_iterations` 次，配置默认 5）：
   - 计算每点协方差（`calcBodyCov` 给 `body_cov_list_`），从 `_state.cov` 推到 world 协方差；
   - `BuildResidualListOMP` 在体素地图找 `point-to-plane` 关联（多层八叉树自顶向下匹配，按 `dis_to_plane / planner_threshold_ / sigma_num_` 过滤）；
   - 用 `point-to-plane` 残差与平面协方差构造 `H/h`，做 IESKF 更新 `_state` 与 `cov`；
   - 若收敛或残差不再下降，跳出。
5. 把 `_state` 写回，更新 `_pv_list`。
6. `imu_prop_enable` 时刷新 `latest_ekf_state / latest_ekf_time / state_update_flg`，触发 `imu_prop_callback` 重置高频外推基点。
7. `pose_output_en`：把 TUM 格式位姿写到 `Log/result/<seq_name>.txt`（用于 evo 评估）。
8. 调 `publish_odometry`：发布 `/aft_mapped_to_init` + tf `camera_init → aft_mapped`。
9. **更新地图**：用最新 `_state` 把 `feats_down_body` 再投到 world，重新算每点协方差（叠加位姿协方差），调 `voxelmap_manager->UpdateVoxelMap(pv_list_)`：
   - 对每个点找对应 `VOXEL_LOCATION`，若不存在则新建 `VoxelOctoTree`；
   - `UpdateOctoTree` 累积点；当层内点数达到阈值时拟合平面（`init_plane`），点过多则 `cut_octo_tree` 切到下层。
10. `map_sliding_en` 时，若位置漂移 > `sliding_thresh` 触发 `mapSliding`，按 `half_map_size` 删除远离当前位置的体素（`clearMemOutOfMap`）。
11. 准备发布点云：`dense_map_en ? feats_undistort : feats_down_body` 投到 world 存到 `pcl_w_wait_pub`。
12. 副发布：仅在 `!img_en` 时此处发 `/cloud_registered`（VIO 模式由 `handleVIO` 接管）；按开关发 `/cloud_effected`、`/planes`；始终发 `/path`、`/mavros/vision_pose/pose`。
13. 打印一张 LIO 计时表（DownSample / ICP / updateVoxelMap / 当前总耗时 / 平均总耗时）。

### 7.2 VIO：`handleVIO`

`LIVMapper.cpp:433-483`

1. 写 `mat_pre.txt`；`pcl_w_wait_pub` 为空（典型于第一帧 VIO 之前没有 LIO 输出）则跳过。
2. 根据 `plot_time` 与 `frame_cnt` 决定本帧是否打开 `vio_manager->plot_flag`（用于离线绘图）。
3. **核心**：`vio_manager->processFrame(img, _pv_list, voxelmap_manager->voxel_map_, time_since_first_lidar)`：
   - 把 LIO 上一步算出的 `pv_list_`（带协方差的世界系点）当作 3D 子图候选；
   - 投影到当前图像，按 `grid_size` 在每格中保留最优点，得到 `SubSparseMap`；
   - 对每个 patch 做仿射变形（`Warp`），按 `patch_pyrimid_level` 由粗到细做光度残差；
   - `inverse_composition_en` 时使用 IC 形式；正常使用 forward；
   - 用 `img_point_cov`（每像素观测方差）和 `inv_expo_cov` 做 ESKF 更新 `_state`（包含逆曝光时间）；
   - `exposure_estimate_en` 时联合估计逆曝光；
   - `raycast_en` 时做体素 raycast 进一步剔除遮挡；
   - 残差大于 `outlier_threshold` 的 patch 当 outlier 丢弃；
   - 渲染 `vio_manager->img_cp / img_rgb` 用于发布。
4. `imu_prop_enable` 时同样刷新高频外推基点。
5. 调 `publish_frame_world`：把 `pcl_w_wait_pub` 累积到 `pcl_wait_pub`（每 `pub_scan_num` 帧发布一次），并按 `vio_manager->new_frame_->w2c` 把每点投影到图像取颜色，组装 RGB 点云发布到 `/cloud_registered`，盲区点用 `blind_rgb_points` 阈值过滤。
6. `publish_img_rgb` 发布 `/rgb_img`。
7. 写 `mat_out.txt` 调试行。

> 重要语义：在 LIVO 模式下，**LIO 与 VIO 的更新都对应 `img_capture_time` 这一时刻**（见 5.3.1/5.3.2），EKF 状态同名 `_state` 会按"先 LIO 后 VIO"的顺序在同一时刻被两次更新；位姿/路径/PCD 主要在 LIO 后发布。

## 8. 高频 IMU 外推 `imu_prop_callback`

`LIVMapper.cpp:712-768`，由 `imu_prop_timer`（4 ms 周期）触发，是另一个独立路径。

- 受 `mtx_buffer_imu_prop` 保护，独立 `prop_imu_buffer / newest_imu / latest_ekf_state / latest_ekf_time`。
- IMU 还在初始化、没有新 IMU、EKF 未完成至少一次更新时直接返回。
- 每次进入：
  - `state_update_flg == true` 表示 EKF 刚完成一次更新：把 `imu_propagate` 重置为 `latest_ekf_state`，丢弃 buffer 里早于 `latest_ekf_time` 的 IMU，再把剩余 IMU 一条条积分到 `imu_propagate`，最后清 `state_update_flg`；
  - 否则只用 `newest_imu` 增量积分一步。
- `prop_imu_once` 是 IMU 离散积分（`LIVMapper.cpp:692-710`）：
  - `acc_avr = acc * G/IMU_mean_acc_norm - bias_a`；
  - `rot_end *= Exp((omg-bias_g)*dt)`；
  - `acc_imu = rot_end * acc_avr + gravity`；
  - `pos_end += vel*dt + 0.5*acc*dt^2;  vel_end += acc*dt`。
- 输出位姿/速度到 `/LIVO2/imu_propagate`，频率近似 IMU 自身频率（`new_imu` 标志保证一次外推消费一个 IMU）。

> 这一路与主循环**共享 `_state` 的快照**（通过 `latest_ekf_state` 拷贝），但**不修改 `_state`**，避免多线程竞争；对外提供低延迟里程计给飞控等。

## 9. 关键状态机时序

LIVO 模式典型节拍（`Δ` = 一次 LIO/VIO 间隔）：

```
t0   ──── 初始化 ────────
       p_imu IMU_init  (前 imu_int_frame=30 帧 IMU)
       imu_need_init = false
       lidar_map_inited = false

t1   sync_packages(WAIT) → LIO ──┐
       processImu (UndistortPcl) │
       handleLIO:                │  首帧 BuildVoxelMap
         - 体素地图建立          │
         - StateEstimation       │
         - UpdateVoxelMap        │
         - 发 /aft_mapped_to_init│
       lio_vio_flg = LIO         │
                                 │
t1+ε sync_packages(LIO)  → VIO ──┤
       processImu (无新 IMU 段)  │
       handleVIO:                │  pcl_w_wait_pub 在 t1 已就绪
         - vio_manager->processFrame
         - 发 /cloud_registered (RGB)
         - 发 /rgb_img           │
       lio_vio_flg = VIO         │
                                 │
t2   sync_packages(VIO)  → LIO ──┤  下一周期，img_capture_time 推进
       ...                       │
                                 │
高频 imu_prop_timer (4ms) ─────► /LIVO2/imu_propagate (并行外推)
                                 ▼
                              退出主循环 → savePCD()
```

## 10. 输出与持久化

- 实时 topic：见 §2.3 列表。
- 文件输出（均位于 `ROOT_DIR = src/fast_livo2/` 的 `Log/`）：
  - `mat_pre.txt`、`mat_out.txt`：每帧前/后的欧拉角、位姿、速度、bias、逆曝光、点数（`handleVIO/handleLIO` 各写一行）。
  - `result/<seq_name>.txt`：TUM 格式轨迹，仅 `pose_output_en` 时由 LIO 写入。
  - `PCD/all_raw_points.pcd` + `PCD/all_downsampled_points.pcd`：`pcd_save_en && pcd_save_interval < 0` 时退出主循环后由 `savePCD()` 一次性写出（`LIVMapper.cpp:633-671`）。
  - `PCD/<n>.pcd` + `PCD/scans_pos.json`：`pcd_save_interval > 0` 时按帧分块由 `publish_frame_world` 滚动写出（`LIVMapper.cpp:1383-1404`）。
  - `Colmap/sparse/0/points3D.txt` + `Colmap/images/...`：`colmap_output_en` 时供后续做 Colmap dense reconstruction（须 `pcd_save_interval == -1`）。

## 11. 关键参数与控制开关速查

| 来源 | 字段 | 影响 |
|------|------|------|
| `common.img_en` / `common.lidar_en` | 决定 `slam_mode_`：LIVO / ONLY_LIO / ONLY_LO |
| `common.ros_driver_bug_fix` | IMU 时间戳整秒纠偏 |
| `common.enable_image_processing` | true=订阅 `CompressedImage`，false=订阅 `Image` |
| `preprocess.lidar_type` | 决定订阅消息类型与 `Preprocess` 分发函数 |
| `extrin_calib.{extrinsic_T,extrinsic_R}` | LiDAR→IMU |
| `extrin_calib.{Pcl,Rcl}` | Camera→LiDAR |
| `time_offset.*` | 修正各传感器时间戳 |
| `imu.imu_int_frame` | IMU 静止初始化所需帧数（默认 30，avia.yaml） |
| `imu.{gyr_cov,acc_cov,b_acc_cov,b_gyr_cov}` | IMU 噪声 |
| `vio.{patch_size,patch_pyrimid_level,grid_size,outlier_threshold,img_point_cov,inv_expo_cov,exposure_estimate_en,inverse_composition_en,raycast_en}` | VIO 行为 |
| `lio.{voxel_size,max_layer,max_points_num,layer_init_num,dept_err,beam_err,min_eigen_value}` | 体素地图与平面拟合阈值（由 `loadVoxelConfig` 读入 `VoxelMapConfig`） |
| `local_map.{map_sliding_en,half_map_size,sliding_thresh}` | 局部地图滑窗 |
| `uav.imu_rate_odom` | 是否启用 4ms 高频外推 |
| `uav.gravity_align_en` | 启动时把世界系旋到 z 轴朝上 |
| `publish.{dense_map_en,pub_scan_num,pub_effect_point_en,blind_rgb_points}` | 发布频率/内容控制 |
| `pcd_save.{pcd_save_en,colmap_output_en,interval,filter_size_pcd}` | 落盘策略 |
| `evo.{seq_name,pose_output_en}` | TUM 轨迹输出 |
| `debug.{plot_time,frame_cnt}` | VIO 离线作图 |

## 12. 已知风险点（与代码对应）

来自 `todo.md` 的四个症状，结合代码可定位的相关位置：

1. **崩溃**：
   - `vio_manager` 构造与 `cam` 加载，`LIVMapper.cpp:195-215`；
   - `voxel_map_` 中 `VoxelOctoTree*` 无锁访问，跨线程时（`imu_prop_callback` 仅读快照状态，主路径写 voxel_map）若有并发使用需排查；
   - `pcd_save_en && colmap_output_en` 时 `Log/Colmap/images` 会被清空递归删除（`LIVMapper.cpp:245-269`），路径错误时风险高。
2. **仿真"错位"/投影错**：
   - `gravity_align_en` 关闭时世界系 z 不一定向上，rviz 上看会"歪"；
   - LIVO 模式中 `img_capture_time` 与 `last_lio_update_time` 两端的点云切分逻辑（`LIVMapper.cpp:1131-1159`）依赖 `curvature` 字段毫秒数正确；当上游 LiDAR 时间不严格单调或 ROS2 bag 转包时 `curvature` 错误会出现"切偏"；
   - 相机外参 `Rcl/Pcl` 写反（注释提示是 *Camera→LiDAR* 的 R/T，但 `vio_manager->setLidarToCameraExtrinsic(cameraextrinR, cameraextrinT)` 的语义需与实际配准一致）。
3. **位姿振荡，与速度相关**：
   - `imu_int_frame` 偏小、`acc_cov/gyr_cov` 偏小都会让 EKF 过度信任 IMU 而出现振荡；
   - VIO `outlier_threshold`、`img_point_cov` 不合适会让光度残差贡献过大；
   - LIO `dept_err / beam_err / min_eigen_value` 影响平面接受率，也会反映在快速运动下。
4. **日志混乱**：
   - 同时存在 `RCLCPP_INFO` 与裸 `cout/printf`（如 `LIVMapper.cpp:381,613-624,931,1279`），并发时穿插严重；
   - `imu_cbk` 每条 IMU 都打 INFO，500Hz 下日志量极大。
