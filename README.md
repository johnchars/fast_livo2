# FAST-LIVO2 ROS2 HUMBLE

Mid360 统一启动及运行时 LIO/LIVO 切换见 [使用说明](docs/mid360_manager.md)。

## FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry

### :star: Acknowledgments

This project extends the following open-source contributions:

- **Original work**: [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2) by Chunran Zheng (HKU MARS Lab).
- **ROS2 Humble port**: [FAST-LIVO2/tree/humble](https://github.com/Robotic-Developer-Road/FAST-LIVO2/tree/humble) by Robotic-Developer-Road.

### 📢 News

- 🔓 **2025-01-23**: Code released!  
- 🎉 **2024-10-01**: Accepted by **T-RO '24**!  
- 🚀 **2024-07-02**: Conditionally accepted.

### 📬 Contact

If you have any questions, please feel free to contact: Chunran Zheng [zhengcr@connect.hku.hk](mailto:zhengcr@connect.hku.hk).

## 1. Introduction

FAST-LIVO2 is an efficient and accurate LiDAR-inertial-visual fusion localization and mapping system, demonstrating significant potential for real-time 3D reconstruction and onboard robotic localization in severely degraded environments.

<div align="center">
    <img src="pics/Framework.png" width = 100% >
</div>

### 1.1 Related video

Our accompanying video is now available on [**Bilibili**](https://www.bilibili.com/video/BV1Ezxge7EEi) and [**YouTube**](https://youtu.be/6dF2DzgbtlY).

### 1.2 Related paper

[FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry](https://arxiv.org/pdf/2408.14035)  

[FAST-LIVO: Fast and Tightly-coupled Sparse-Direct LiDAR-Inertial-Visual Odometry](https://arxiv.org/pdf/2203.00893)

### 1.3 Our hard-synchronized equipment

We open-source our handheld device, including CAD files, synchronization scheme, STM32 source code, wiring instructions, and sensor ROS driver. Access these resources at this repository: [**LIV_handhold**](https://github.com/xuankuzcr/LIV_handhold).

### 1.4 Our associate dataset: FAST-LIVO2-Dataset
Our associate dataset [**FAST-LIVO2-Dataset**](https://connecthkuhk-my.sharepoint.com/:f:/g/personal/zhengcr_connect_hku_hk/ErdFNQtjMxZOorYKDTtK4ugBkogXfq1OfDm90GECouuIQA?e=KngY9Z) used for evaluation is also available online.

### MARS-LVIG dataset
[**MARS-LVIG dataset**](https://mars.hku.hk/dataset.html)：A multi-sensor aerial robots SLAM dataset for LiDAR-visual-inertial-GNSS fusion.

### 1.5 Our LiDAR-camera calibration method
The [**FAST-Calib**](https://github.com/hku-mars/FAST-Calib) toolkit is recommended. Its output extrinsic parameters can be directly filled into the YAML file.

## 2. Prerequisited

### 2.1 Ubuntu and ROS

Ubuntu 22.04.  [ROS Installation](http://wiki.ros.org/ROS/Installation).

### 2.2 PCL && Eigen && OpenCV

PCL>=1.8, Follow [PCL Installation](https://pointclouds.org/). 

Eigen>=3.3.4, Follow [Eigen Installation](https://eigen.tuxfamily.org/index.php?title=Main_Page).

OpenCV>=4.2, Follow [Opencv Installation](http://opencv.org/).

### 2.3 Sophus

#### Binary installation
```bash
cd ~
git clone https://github.com/strasdat/Sophus.git -b 1.22.10
cd Sophus
mkdir build && cd build && cmake ..
make
sudo make install
```

### 2.4 Vikit

Vikit provides essential camera models, math utilities, and interpolation functions. As an ament package for ROS2, download its source into your colcon workspace's src folder. Additionally, I've added OpenCV fisheye distortion correction to the equidistant camera model in vikit_common.

```bash
# Different from the one used in fast-livo1
cd ~
git clone https://github.com/Rhymer-Lcy/rpg_vikit_ros2_fisheye.git
mkdir -p ~/fast/src/
cp -r ./rpg_vikit_ros2_fisheye/{vikit_common,vikit_ros} ~/fast_ws/src/
```

Thanks to the following repositories for the code reference:

- [xuankuzcr/rpg_vikit](https://github.com/xuankuzcr/rpg_vikit)
- [integralrobotics/rpg_vikit](https://github.com/integralrobotics/rpg_vikit)

### 2.5 **livox_ros_driver2**

Follow [livox_ros_driver2 Installation](https://github.com/Livox-SDK/livox_ros_driver2).

```bash
cd ~/fast_ws/src/
git clone https://github.com/Livox-SDK/livox_ros_driver2.git ws_livox/src/livox_ros_driver2
```

why not use `livox_ros_driver`? Because it is not compatible with ROS2 directly. actually i am not think there s any difference between [livox ros driver](https://github.com/Livox-SDK/livox_ros_driver.git) and [livox ros driver2](https://github.com/Livox-SDK/livox_ros_driver2.git) 's `CustomMsg`, the latter 's ros2 version is sufficient.

## 3. Build

Clone the repository and colcon build:

```
git clone https://github.com/Rhymer-Lcy/FAST-LIVO2-ROS2-MID360-Fisheye.git
cd livox_ros_driver2
./build.sh humble
source ~/fast_ws/install/setup.bash
```

## 4. Run our examples

### Mid360 启动与 LIO/LIVO 切换服务

统一启动入口只创建一个算法节点 `/fast_livo2`，同时提供建图和配置切换服务：

```bash
source install/setup.bash
ros2 launch fast_livo mid360.launch.py mode:=lio use_sim_time:=false
```

`mode:=livo` 可直接启动视觉融合模式。原 `lio_mid360.launch.py` 和
`livo_mid360_with_cam.launch.py` 仍可使用，默认分别启动 LIO 和 LIVO。
传感器驱动需单独启动。

| 接口项 | 说明 |
| --- | --- |
| 服务名（默认命名空间） | `set_livo_mode` |
| 服务类型 | `std_srvs/srv/SetBool` |
| 请求 `bool data` | `false` 加载 LIO 配置；`true` 加载 LIVO 配置 |
| 响应 `bool success` | `true` 表示配置已应用或参数未变化；`false` 表示解析或初始化失败，保留旧实例 |
| 响应 `string message` | 说明是否重建、参数是否未变化，或具体失败原因 |

```bash
# 切换到 LIVO（LiDAR + IMU + 相机）
ros2 service call /set_livo_mode std_srvs/srv/SetBool '{data: true}'

# 切换到 LIO（LiDAR + IMU）
ros2 service call /set_livo_mode std_srvs/srv/SetBool '{data: false}'
```

| 启动参数 | 默认配置 | 要求 |
| --- | --- | --- |
| `lio_params_file` | `config/mid360.yaml` | `common.img_en: 0` |
| `livo_params_file` | `config/mid360_with_cam.yaml` | `common.img_en: 1` |
| `camera_params_file` | `config/d435i.yaml` | 相机标定，当前 LIO 初始化也需要加载 |

服务每次调用都会重新读取所选模式的完整 YAML 和相机参数。合并后的参数未变化时
返回 `Configuration unchanged`，保留当前状态；参数变化时在帧间重建 `LIVMapper`，
成功后返回 `Configuration applied; mapper reset`。修改 YAML 后，再调用同一模式
即可重新加载。也可先更换节点的配置路径，再调用服务：

```bash
ros2 param set /fast_livo2 livo_params_file /absolute/path/new_livo.yaml
ros2 service call /set_livo_mode std_srvs/srv/SetBool '{data: true}'
```

`mode` 参数仅用于选择初始模式，运行时切换请调用上述服务。
直接修改 `/fast_livo2` 的参数不会同步更新算法内部状态。

**重建会清空滤波器状态、传感器缓存、局部地图和轨迹，并重新建立里程计原点。**
服务返回成功仅表示组件初始化完成，设备仍需静止完成 IMU 初始化。
若同时运行 `slam_backend`，需由上层协调后端重置或新会话，本服务不会自动重置后端。
开启文件输出时，新会话沿用原有文件路径及覆盖规则。

完整启动参数、生命周期及验证方法见 [Mid360 管理接口使用说明](docs/mid360_manager.md)。

Download our collected rosbag files via OneDrive ([**FAST-LIVO2-Dataset**](https://connecthkuhk-my.sharepoint.com/:f:/g/personal/zhengcr_connect_hku_hk/ErdFNQtjMxZOorYKDTtK4ugBkogXfq1OfDm90GECouuIQA?e=KngY9Z)). 

### convert rosbag

convert ROS1 rosbag to ROS2 rosbag
```bash
pip install rosbags
rosbags-convert --src Retail_Street.bag --dst Retail_Street
```
- [gitlab rosbags](https://gitlab.com/ternaris/rosbags)
- [pypi rosbags](https://pypi.org/project/rosbags/)

### change the msg type on rosbag

Such as dataset `Retail_Street.db3`, because we use `livox_ros2_driver2`'s `CustomMsg`, we need to change the msg type in the rosbag file. 
1. use `rosbags-convert` to convert rosbag from ROS1 to ROS2.
2. change the msg type of msg type in **metadata.yaml** as follows:

**metadata.yaml**
```diff
rosbag2_bagfile_information:
  compression_format: ''
  compression_mode: ''
  custom_data: {}
  duration:
    nanoseconds: 135470252209
  files:
  - duration:
      nanoseconds: 135470252209
    message_count: 30157
    path: Retail_Street.db3
    ..............
    topic_metadata:
      name: /livox/lidar
      offered_qos_profiles: ''
      serialization_format: cdr
-     type: livox_ros_driver/msg/CustomMsg
+     type: livox_ros_driver2/msg/CustomMsg
      type_description_hash: RIHS01_94041b4794f52c1d81def2989107fc898a62dacb7a39d5dbe80d4b55e538bf6d
    ...............
.....
```

### Run the demo

Do not forget to `source` your ROS2 workspace before running the following command.

```bash
ros2 launch fast_livo mapping_aviz.launch.py use_rviz:=True use_sim_time:=True
ros2 bag play -p Retail_Street  # Use space bar to play/pause
```

```bash
ros2 launch fast_livo mapping_aviz_metacamedu.launch.py use_rviz:=True use_sim_time:=True  # Configuration for MID360-Fisheye dataset
ros2 bag play -p $BAG_PATH  # Use space bar to play/pause (self-collected MID360-Fisheye dataset)
```

### Optional wheel-odometry TF output

The `frames.publish_frame_id` parameter controls whether FAST-LIVO2 publishes its body pose directly or converts it
to a parent frame supplied by another odometry source:

```yaml
frames:
  world_frame_id: "lio"
  body_frame_id: "base_link"
  publish_frame_id: "odom"
```

With an external `odom -> base_link` TF, FAST-LIVO2 computes and publishes
`T_lio_odom = T_lio_base_link * inverse(T_odom_base_link)`. Both `/aft_mapped_to_init` and the optional TF broadcast
then represent `lio -> odom`. Set `publish_frame_id: ""` when no external wheel odometry is available; the output
falls back to `world_frame_id -> body_frame_id`.

When `publish_frame_id` is enabled, consumers that require the original body pose must resolve the complete
`world_frame_id -> publish_frame_id -> body_frame_id` TF chain instead of treating `/aft_mapped_to_init` as a body
pose directly. The transformed odometry covariance remains the FAST-LIVO2 state covariance approximation because
TF does not include the wheel-odometry covariance.

## 5. License

The source code of this package is released under the [**GPLv2**](http://www.gnu.org/licenses/) license. For commercial use, please contact me at <zhengcr@connect.hku.hk> and Prof. Fu Zhang at <fuzhang@hku.hk> to discuss an alternative license.
