# Uni-Mapper 动态点检测（C++ / ROS 2）

## 目标和集成位置

基于 [Uni-Mapper, IEEE T-IV 2025, arXiv:2507.20538](https://arxiv.org/abs/2507.20538) 第 IV 节 Eq. (1)–(8) 和 Algorithm 1 实现在线几何动态点检测（不是 HMM-MOS / DUFOMap）。

在 KILO 完成去畸变、ESKF 位姿估计以及现有地图更新之后，ROS 2 `RosInterface::run()` 将已经转换至 `camera_init` 的 `ProcessResult::cloud_world` 交给独立的 `DynamicDetectionRos` 观察器。**只做检测，不修改原来的点云、匹配类型、ESKF、GaussianVoxelMap、Backend 子图、回环或因子图。** 原有所有 ROS 话题保持不变。默认关闭，ROS 2 启动参数可覆盖 YAML 设置。

```text
KILO::process() ──> cloud_world（已经去畸变、世界系、前端降采样）
        └──────────> 原地图/原 Backend/原发布（不变）
                            │
                            └──> bounded queue ──> DOR worker
                                   └──> gravity-aligned keyframe
                                       └──> PCA + G/C + I/E + Bayes
                                           └──> ROS 2 分类点云/概率/诊断
```

`dynamic_detector.h/.cc` 只依赖 Eigen 和 STL；`dynamic_detection_ros.h/.cc` 为 ROS 2 适配层。ROS 1 原接口不变，当前不发布检测话题。

## 编译运行

```bash
cd /home/x/workspace/austin_code/kilo_map_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
colcon build --packages-select legkilo --symlink-install \
  --cmake-args -DLEGKILO_ROS_VERSION=2 -DLEGKILO_BUILD_TESTS=ON
source install/setup.bash
```

启动现有 SLAM 节点，启用检测，并打开专用 RViz：

```bash
ros2 launch legkilo dynamic_detection.launch.py \
  config_file:=$PWD/src/kilo-map/legkilo/config/mid360_20261030.yaml
```

可使用任意原项目的配置，例如 NCLT / Ouster / Hesai / Livox。`rviz:=false` 不打开 RViz；`enable:=false` 关闭观察器。也可以在现有配置内设置 `dynamic_detection_enable: true`，或通过 `ros2 run legkilo legkilo_node --config_file /path/to/config.yaml --ros-args -p dynamic_detection_enable:=true` 覆盖。启动参数在初始化时读取，不支持运行中切换或修改算法参数。

将传感器实际数据/现有 bag 回放给 Leg-KILO，根据原项目正常使用方式即可，不需额外同步点云和里程计话题。检测引擎对积累 **关键帧** 发布，不是每个 LiDAR 消息；`dynamic_detection_accumulate_scans: 1` 可切为每次前端输出检测。

### ROS 2 输出

默认命名空间 `/legkilo/dynamic_detection/`（`dynamic_detection_topic_prefix` 可配置）：

| 后缀 | 消息类型/语义 |
|---|---|
| `raw` | `PointCloud2`，积累后的全部有效点（XYZ） |
| `retained` | `PointCloud2`，未判为动态的点；包含未知点，不代表全部真静态 |
| `dynamic` | `PointCloud2`，被判为动态的点 |
| `ground` | `PointCloud2`，地面点 |
| `candidate` | `PointCloud2`，非地面动态候选点，含已标记动态点 |
| `probability` | `PointCloud2`，`intensity` 为每点动态概率（0–1，非原始反射强度） |
| `classified` | `PointCloud2`，`label` 为 0 Other/Unknown、1 Ground、2 Candidate、3 Dynamic |
| `stats` | `std_msgs/String` JSON，点数、先前关键帧数、自由列数、窗口耗时、丢帧等 |

固定坐标系 `camera_init`，时间戳取当前积累帧最后一帧的 `lidar_end_time`。固定重力对齐旋转只用于体素索引，输出点坐标保持原世界系。ROS QoS Reliable / Volatile / KeepLast(1)。

```bash
ros2 topic echo /legkilo/dynamic_detection/stats
ros2 topic hz /legkilo/dynamic_detection/dynamic
```

在 RViz 中显示红色 Dynamic 与灰蓝 Retained，可单独打开 Ground（绿）/Candidate（黄）/Raw 或概率图。注意检测点云是关键帧局部积累数据，不是全局地图。现有 KILO 内置 viewer 未新增面板；用附带 RViz 配置观察即可。

## 原理与参数

1. 把前端世界点绕首次有效重力方向旋转到固定的 Z-up 计算系。Identity 初始化模式也适用；LO 无重力时假设原世界系 Z-up。发生时间回跳/大间隔/队列溢出时重置历史，防止在不同坐标或时间序列中混入旧证据。
2. 按粗体素 $L_c$ 统计质心和协方差，使用 Eigen PCA 最小特征值与法向判平面与朝上；同粗 XY 有更低体素时拒绝为地面。地面 G 及邻接 26 粗体素 C 的局部地面平面用于区分地面和候选非地面点。
3. 细体素 $L_f$ 记录全部占据点的哈希 I。地面与最近非地面之间的垂直开区间为 E；以细 XY→(lower_z,upper_z) 压缩存储，不分配每个自由体素。未知区域不等于自由空间，已占据证据优先。`observed` 仅推断有地面观测的细 XY 列，`coarse` 在有地面支持的粗列推断，更接近原论文但稀疏数据可能误删。
4. 当前候选点仅查询之前 N 个关键帧。占据证据降低概率，自由证据增大概率，未知不更新。累积 log odds：$l = n_f \log(p_f/(1-p_f)) + n_o \log(p_o/(1-p_o))$，概率 $p=1/(1+\exp(-l))$。超过阈值且达到最低自由命中次数即标为 Dynamic；当前测量在分类后加入滑窗。
5. 观察器异步处理；有限队列溢出时丢弃积压扫描并清空历史，避免拖慢主线程和跨缺失数据误判。到点数上限会跳过过大的扫描并重置；停止时丢弃队列和不足一关键帧的末尾数据。点云输出和历史只由 worker 持有，主线程只提交共享只读点云及当前重力值。

| YAML 键（`dynamic_detection_` 前缀） | 默认 | 说明 |
|---|---:|---|
| enable | false | 启用观察器 |
| accumulate_scans | 5 | 每次关键帧输入扫描数，可设为 1 |
| coarse_size / fine_size | 2.0 / 0.2 m | 论文示例；整数倍率 |
| ground_angle_deg | 30 | 论文 |
| ground_margin | 0.1 m | 论文 |
| planar_variance | 0.01 m² | 复现假设，论文未给具体阈值 |
| min_plane_points | 6 | PCA 最少有效点 |
| history_size | 10 | 历史关键帧数量 |
| p_free / p_occupied | 0.7 / 0.3 | 复现假设，论文未明确模型概率 |
| threshold | 0.5 | 论文判定条件 |
| min_free_hits | 2 | 保守 ROS 默认；原始算法复现实验设置 1 |
| support | observed | 保守；`coarse` 可产生更多推断空域 |
| max_free_height | 4 m | 无上方命中的有限高度近似 |
| queue_size | 20 | 异步扫描队列上限 |
| max_points | 250000 | 每积累关键帧点数上限 |
| max_gap_sec | 2.0 | 过大时间间隔重置历史 |

前端 `voxel_grid_resolution`、`voxel_grid_target_num` 可能让输入过稀，动态检测精度需实测（例如 NCLT 原配置约 3000 点/帧且 0.5 m 降采样，检测 fine=0.2 m 不会凭空恢复密度）。对高密度原始去畸变点的检测是后续可选优化，不应把它当作当前所用输入。地面/自由空间推断在斜坡、楼板、遮挡、低密度数据和位姿漂移下可能出现误判，第一帧没有历史、历史窗口不回溯；这也是选择先观察后考虑地图过滤的原因。论文未明确的概率和边界参数均为实现选择，不声称作者原始代码完全复现。

## 独立 C++ 实验（不需要 ROS 传感器或 ESKF）

同一 C++ Detector 编译进 `dynamic_detection_replay`，直接读 PCD / KITTI BIN 点云与 12 列 KITTI 位姿（Z-up / world-from-sensor），按索引排序严格一一对应。支持 `--start` / `--end`（半开区间）和 `--accumulate`。`--labels` 仅支持 SemanticKITTI moving 252–259 语义 ID（0/1 忽略），不直接假定 HeLiMOS 的实际 label 编码。需按数据集对齐点云、轨迹、外参，HeLiMOS 格式适配另行验证。

```bash
S=/home/x/workspace/austin_code/LIO-SLAM-ROS2/maps/nclt/2013-01-10-full/session
ros2 run legkilo dynamic_detection_replay --session "$S" \
  --start 380 --end 480 --accumulate 5 --support observed --min-free-hits 2 \
  --output /tmp/kilo_nclt_dor
```

写入 raw_map.pcd/retained_map.pcd/dynamic_map.pcd、frames.csv、summary.json 和参数。要求输出目录不存在。离线工具当前将点累计在内存，超大数据集请分段使用。有真值时才报告召回率、静态保留率和 F1。

## 本机验证记录（2026-12-24）

ROS 2 Humble、Ubuntu 22.04、GCC 11、C++17、Release；在当前分支 `feat--新增动态点检测功能` 的 `ef6512b` 代码副本中编译，`legkilo_node`、`dynamic_detection_replay` 和测试 target 完整构建成功。ROS 测试实测话题发布、倾斜世界系的重力对齐、点数、标签字段、时间戳和时间回跳清历史。未使用真实传感器运行整套 KILO 或实际打开 RViz 界面。

| 数据/模式 | 输入点 | 动态点 | C++ 核心均值 |
|---|---:|---:|---:|
| 合成 | 204932 | 3851 | 1.98 ms/帧 |
| NCLT 380–479 / coarse 1-hit | 636817 | 61320 | 13.74 ms/关键帧 |
| NCLT 380–479 / observed 2-hit | 636817 | 2063 | 9.29 ms/关键帧 |

在相同数据/参数上，检测点总数与前一版 NumPy 原型一致；合成有 GT 样本召回 91.69%、静态保留 100%、F1 95.67%。NCLT 没有逐点 GT，不能将剔除点比例当检测准确率。时间仅核心检测计算，不含 ROS、前端、磁盘或可视化。

```bash
ctest --test-dir build/legkilo -R '^(dynamic_detection|dynamic_detection_ros|frontend_registration_output)$' --output-on-failure
```
