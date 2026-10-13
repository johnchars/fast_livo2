# Mid360 统一启动与模式切换

```bash
colcon build --packages-select fast_livo --symlink-install
source install/setup.bash
ros2 launch fast_livo mid360.launch.py mode:=lio use_sim_time:=false
```

`mode:=livo` 可直接以视觉融合模式启动。原 `lio_mid360.launch.py` 和
`livo_mid360_with_cam.launch.py` 转发到统一入口，默认分别为 LIO 和 LIVO；
旧参数 `lidar_params_file` 和 `avia_params_file` 仍可用。

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `mode` | `lio` | 初始模式，只接受 `lio`、`livo` |
| `lio_params_file` | `config/mid360.yaml` | LIO 完整参数，`common.img_en` 必须为 0 |
| `livo_params_file` | `config/mid360_with_cam.yaml` | LIVO 完整参数，`common.img_en` 必须为 1 |
| `camera_params_file` | `config/d435i.yaml` | 相机标定；当前实现的 LIO 初始化也需要它 |
| `use_sim_time` | `false` | 应用于算法节点及 RViz |
| `use_rviz` | `false` | 启动 RViz |

## 服务

```bash
# 完整加载 LIVO 配置，成功初始化后返回 success=true
ros2 service call /set_livo_mode std_srvs/srv/SetBool '{data: true}'

# 完整加载 LIO 配置
ros2 service call /set_livo_mode std_srvs/srv/SetBool '{data: false}'
```

每次调用重新读取配置文件，并比较合并后的参数。相同参数不重建，返回
`Configuration unchanged`；因此修改 YAML 后可再次调用同一模式来应用变化。
任何参数变化都按需要重建处理，目前没有可保留地图的动态参数白名单。

可通过节点的标准参数服务修改文件路径，再调用模式服务加载：

```bash
ros2 param set /fast_livo2 livo_params_file /absolute/path/new_livo.yaml
```

`mode` 仅表示启动模式，切换请调用服务。当前实际参数可从 `/fast_livo2` 查询。
不支持直接对建图节点执行 `ros2 param set` 来更新算法内部状态。
YAML 使用 ROS 原生规则解析，支持 `/**` 和匹配建图节点名称/命名空间的选择器；
相机文件排在 profile 文件之后，`use_sim_time` 最后覆盖。
配置选择器匹配实际节点名称和命名空间，包括 launch/CLI 的重命名。
管理参数与算法参数属于同一节点，profile YAML 中的控制参数不会覆盖启动模式、文件路径和时钟设置。

## 生命周期及边界

只有 `/fast_livo2` 一个算法节点。`MapperManager` 是普通 C++ 管理对象，
`LIVMapper` 使用它传入的同一个节点；重建时节点和切换服务始终保留。
服务回调记录请求，等 `spin_some` 执行结束后，在帧间解析参数并替换算法对象，
防止销毁仍在执行回调的实例。移除新配置中缺失的旧参数，让其恢复算法默认值；
参数解析或构造异常返回 `success=false`，恢复旧参数，原实例继续运行。
服务成功表示组件初始化完成，**不表示 IMU 初始化完成或已经输出有效里程计**。
切换服务在 `/clock` 尚未发布时也可处理请求。
服务相对名称为 `set_livo_mode`，默认命名空间下为 `/set_livo_mode`；
若设置命名空间 `/robot`，则调用 `/robot/set_livo_mode`。

重建清空滤波器状态、IMU/图像/点云缓存、局部地图和轨迹，里程计原点重新建立。
设备需重新静止完成 IMU 初始化；如果同时运行后端，需由上层协调后端重置或新会话，
本服务不会自动重置 `slam_backend`。

文件输出沿用原程序路径和覆盖规则。切换前调用旧实例的 `savePCD()`，
开启 COLMAP、PCD 或轨迹输出时，请先归档需要保留的结果；新实例可能覆盖原输出。
默认两套 Mid360 配置关闭这些输出。

其他传入 YAML 的旧传感器 launch 继续使用直接建图模式，不创建切换服务。
本 launch 只启动算法和可选 RViz，传感器驱动需单独启动。

## 验证

编译及现有测试：

```bash
colcon build --packages-select fast_livo --symlink-install
ctest --test-dir build/fast_livo --output-on-failure
```

无需传感器的集成检查（在单独本机 ROS domain 中执行）：

```bash
source install/setup.bash
ROS_DOMAIN_ID=176 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/fast_livo_manager_test \
  python3 src/fast_livo2/test/test_manager_switching.py
```

此检查覆盖双向和重复切换、修改同模式 YAML、错误配置保留原实例，以及冻结仿真时钟下的服务响应。
它不验证真实传感器数据下的建图精度或后端连续性。

有传感器数据的切换验证可设置 `FAST_LIVO_TEST_BAG`：

```bash
source install/setup.bash
ROS_DOMAIN_ID=176 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/fast_livo_manager_test \
  FAST_LIVO_TEST_BAG=/absolute/path/to/bag \
  python3 -u src/fast_livo2/test/test_manager_switching.py
```

数据包需包含 `/livox/lidar`、`/livox/imu`、`/d435i/color/image_raw` 及所需的
`/tf`、`/tf_static`，图像尺寸与相机标定匹配。测试在每次切换前后等待 IMU 初始化及
非空点云输出，并在 LIVO 模式检查 RGB 点云，覆盖实际建图后的对象释放。

## 已修复的切换崩溃

若旧版本在已有点云后切换时报 `exit code -11`，一种已确认原因是 x86 的
`-march=native` 启用了 AVX，使本项目 Eigen 内存分配/释放规则与系统 PCL 不一致。
PCL 在体素滤波中分配输出缓冲区，旧 mapper 析构时却按另一种对齐规则释放，触发段错误；
无传感器、空点云的切换测试不会触发它。

当前 CMake 保留 `-mtune=native` 的 CPU 调度优化，使用与系统 PCL/vikit 兼容的
基线指令集。`pcl_cloud_lifetime_test` 验证系统 PCL 分配的非空点云可以在本项目中释放。
不要给本包单独恢复 `-march=native` 或 AVX 编译选项，除非相关依赖也采用一致的 Eigen ABI。
更新后重新编译 `fast_livo` 并重启算法进程。
