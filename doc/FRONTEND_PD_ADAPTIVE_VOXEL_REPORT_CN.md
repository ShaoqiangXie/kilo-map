# kilo-map 前端 PD 动态栅格化集成与实测报告

**2026-12-18** · ROS 2 Humble · `kilo-map/legkilo` · `地图管理分支`，基于 `ef6512b` 的工作区改动

**参考实现** · `LIO-SLAM-ROS2` 的 SE(3)-LIO，版本 `edeb7b9`

## 1. 结论与使用建议

**PD 自适应体素降采样已接入 KILO 前端，建议保留为可选模式。** 控制器每帧调整一次扫描体素边长，首帧建图及后续配准都使用当帧正式采样结果。高斯地图仍按 `voxel_size` 建格，两套启动配置都保持 0.5 m。

在 NCLT 的 4,500 帧回放中，同一帧内，正式采样与目标点数的平均绝对误差比试采样小 **27.54%**。与项目原有配额采样相比，PD 模式平均少用 **11.19%** 的点，但平均匹配率下降 **3.51 个百分点**，前端平均耗时增加 **4.35 ms**。这组数据支持使用 PD 调节点数，尚未证明轨迹精度或实时性改善。

| 全段指标 | 原模式，固定边长加配额 | PD 模式 |
|---|---:|---:|
| 扫描体素边长 | 0.500 m | 0.194～1.000 m |
| 每帧平均输入点数 | 35,024 | 35,024 |
| 每帧平均输出点数 | 4,187 | 3,719 |
| 单帧输出点数范围 | 2,251～4,500 | 1,912～5,436 |
| 平均匹配率 | 82.99% | 79.48% |
| 降采样平均耗时 | 4.25 ms | 14.44 ms |
| 前端平均耗时 | 77.95 ms | 82.31 ms |
| 前端耗时 P95 | 94.73 ms | 104.44 ms |
| 前端耗时超过 100 ms 的帧数 | 59 | 473 |

首帧只初始化地图，匹配率取随后 4,499 帧的逐帧算术平均，保留零匹配帧。其余全段指标含首帧。两组回放并行执行，部分时段还有编译任务，计时仅反映本轮主机负载。100 ms 是按 10 Hz 选取的参考线，超时帧数不能直接换算成丢帧数。

![NCLT 全程的扫描体素边长、同帧点数绝对误差和两种模式的前端匹配率](fig/pd_voxel_nclt_20120429.png)

*图 1　每 25 帧取一个不重叠窗口。中图先逐帧计算与目标的绝对差，再对窗口求均值。上下两图对比两种采样策略，中图只比较 PD 内部的两次采样。*

[逐帧对照数据（CSV，4,500 行）](examples/pd_voxel_nclt_20120429.csv)

## 2. 在本机启用与检查

### 2.1 启动

本工作区已经编译安装。新终端先加载环境，再按数据源选择一条启动命令。

```bash
cd /home/x/workspace/austin_code/kilo_map_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

**MID360** 使用 `/livox/lidar` 的 PointCloud2 和 `/livox/imu`。当前配置读取逐点 `timestamp`，其单位为绝对纳秒。使用 Livox CustomMsg 时需要另行匹配消息解析配置。

```bash
ros2 launch legkilo adaptive_voxel.launch.py profile:=mid360
```

**NarrowWide Handheld-A-02** 使用 `/velodyne_points` 和 `/vectornav/IMU`，逐点 `time` 为相对秒。下面的命令适用于外部播放器发布 `/clock` 的情况。没有 `/clock` 时省略 `use_sim_time:=true`。

```bash
ros2 launch legkilo adaptive_voxel.launch.py profile:=narrowwide use_sim_time:=true
```

节点启动后，从传感器、Viewer 的 **Rosbag Playback** 或外部播放器选择一路输入。用外部播放器并启用仿真时间时，另开终端加载相同环境，执行 `ros2 bag play /path/to/bag --clock`，将路径替换为匹配的记录。

| 启动配置 | `legkilo/config/` 下的源文件 | 初始边长 | PD 边长范围 | 原采样方式 |
|---|---|---:|---:|---|
| `mid360`（默认） | `mid360_20261030.yaml` | 0.50 m | 0.02～1.00 m | 模式 1，按体素配额抽点 |
| `narrowwide` | `narrowwide_handheld_a02_fixed.yaml` | 0.25 m | 0.02～0.30 m | 模式 0，每格一个分组中间点 |

两个源文件中 `adaptive_voxelization.enable` 均为 `false`。`adaptive_voxel.launch.py` 在运行副本中将其改为 `true`，同时为本次运行生成独立的结果目录。NarrowWide 源文件名中的 `fixed` 表示原有基线，实际开关以运行副本为准。

### 2.2 确认生效与切回原模式

1. 查看启动日志中的 `Adaptive PD scan voxelization`，核对初始边长、限幅和目标区间。
2. 打开 **View → Frontend Registration → History**。`PD scan voxel size` 显示边长，`PD scan points` 显示试采样、目标和正式采样点数。面板保留最近 300 帧。
3. 按启动日志中的目录名进入 `src/kilo-map/legkilo/result/mid360_pd_*/` 或 `narrowwide_pd_*/`。核对 `config.yaml` 和 `frontend_diagnostics.csv`。两套配置均开启了 CSV。

> **切回原模式前先保留旧结果。** 后端启动时会清空本次指定的结果目录。默认 `mid360.py` 复用 `legkilo/result/mid360_20261030/`。确认其中的历史结果已妥善保存，再停止当前节点并按需运行 `ros2 launch legkilo mid360.py`。NarrowWide 原模式使用 `ros2 launch legkilo narrowwide_fixed.launch.py`，该入口默认启用仿真时间并创建独立目录。

## 3. 接入位置与采样流程

参考工程的 `SE3_LIO::estimatePose()` 先用 IMU 预测并对整帧去畸变，再调用采样器。KILO 在第一阶段按点时间分桶，边预测、边匹配、边补偿运动。因此这次集成把 PD 放在 `KILO::process()` 的原有降采样入口，先选点，再让原有滤波器处理这些点的采样时刻。

```mermaid
flowchart TD
    A["预处理后保留的完整扫描，含逐点时间"] --> B{"启用 PD？"}
    B -->|否| C["原有 VoxelGrid，模式 0 或 1"]
    B -->|是| D["按外参计算机体系坐标，用旧边长试采样"]
    D --> E["统计非空体素数和距离中位数，计算目标点数"]
    E --> F["计算动态增益，更新边长并限幅"]
    F --> G["按新边长从完整扫描选出原始雷达点"]
    A --> G
    F -.-> H["保留边长、试采样误差、时间和尺度窗口"]
    H -.->|下一帧| D
    C --> I{"首帧？"}
    G --> I
    I -->|是| J["初始化状态与地图"]
    I -->|否| K["Stage-1 逐点 ESKF 与运动补偿"]
    K --> L["可选 Stage-2 整帧 IESKF"]
    L --> M["更新固定分辨率的高斯体素地图"]
```

- **坐标与选点。** 先用雷达到 IMU 的外参将点变换到机体系，按边长对三个坐标分别向下取整分格。每格保留离体素中心最近的原始点，等距时保留输入顺序靠前的点。传给 Stage-1 的仍是原始雷达坐标、强度和 `curvature` 中的相对时间。
- **两次采样共享完整输入。** 边长缩小时，先前落在同一格的多个点有机会重新分开。边长完全不变时，直接复用试采样结果。每帧只更新一次边长。
- **原有模式互斥。** 模式 0 取排序分组的中间索引，模式 1 根据体素数分配配额并按需全局裁剪。PD 单独统计非空体素数，跳过 `voxel_grid_mode`、`voxel_grid_target_num` 和 `voxel_grid_overshoot`，避免配额改变反馈信号。

## 4. 每帧怎样计算 PD 边长

### 4.1 根据场景尺度确定目标点数

记当前帧为 $k$，上帧更新的边长为 $L_{k-1}$。首帧使用 `voxel_grid_resolution`，先将它限制到允许范围。试采样保留 $N_k^{\mathrm{probe}}$ 个点。对这些点到机体系原点的距离取中位数 $m_k$，偶数个距离取中间偏大的值。

用最近最多 $W$ 帧中位数的均值 $S_k$ 表示场景尺度。窗口尚未填满时用已有的 $n$ 帧计算。用 $S_{\mathrm{ref}}$ 表示配置的尺度阈值。

$$
S_k=\frac{1}{n}\sum_{j=0}^{n-1}m_{k-j},
\qquad
s_k=\min\left(1,\frac{S_k}{S_{\mathrm{ref}}}\right)
$$

$$
N_k^\star=N_{\min}+(N_{\max}-N_{\min})\left[1-(1-s_k)^q\right]
$$

两套配置使用 $W=5$、$S_{\mathrm{ref}}=30\,\mathrm{m}$、$q=2$、$N_{\min}=1000$、$N_{\max}=4000$。平滑尺度为 10 m 时，目标约为 2,667 点。达到 30 m 后，目标保持在 4,000 点。

### 4.2 用带符号的误差决定方向

$t_k$ 为本帧扫描结束时间，单位为秒。首帧和重置后的第一帧使用 0.1 s，前一误差取零。之后按相邻扫描结束时间计算帧间隔。

$$
\Delta t_k=\max(t_k-t_{k-1},10^{-6}),\quad
e_k=N_k^{\mathrm{probe}}-N_k^\star,\quad
\dot e_k=\frac{e_k-e_{k-1}}{\Delta t_k}
$$

$e_k>0$ 时，P 项增大体素，通常会少留点。$e_k<0$ 时，P 项缩小体素。D 项取决于相邻两帧误差的变化。控制器保存试采样误差供下一帧使用。

### 4.3 确定增益、限幅并重采样

令 $a_e$ 和 $a_d$ 分别为误差和误差变化的灵敏度参数。增益由场景尺度和误差幅度共同决定。

$$
r_p=\min\left(1,\frac{|e_k|}{a_e N_k^\star}\right),\qquad
r_d=\min\left(1,\frac{|e_k-e_{k-1}|}{a_d N_k^\star}\right)
$$

$$
\begin{aligned}
K_{p,k}&=K_{p,\min}+(K_{p,\max}-K_{p,\min})\sqrt{s_k r_p},\\
K_{d,k}&=K_{d,\min}+(K_{d,\max}-K_{d,\min})\sqrt{s_k r_d}.
\end{aligned}
$$

$$
L_k=\operatorname{clamp}\left(
L_{k-1}+K_{p,k}e_k+K_{d,k}\dot e_k,\;L_{\min},\;L_{\max}
\right)
$$

D 增益归一化时约去了时间间隔，实际 D 项仍要用每秒的点数变化率。重复或回退的有效扫描时间会重置控制器的边长、窗口和前一误差。KILO 在入口跳过空点云、非有限扫描时间或缺少必要传感器数据的帧。

### 4.4 用第 500 帧复算一次

帧号从 0 开始。第 500 帧距首帧结束约 50.525 s，共有 12,795 个预处理后的输入点。

| 量 | 第 499 帧 | 第 500 帧 | 第 501 帧 |
|---|---:|---:|---:|
| 试采样边长（mm） | 243.869 | 204.502 | 198.252 |
| 试采样点数 | 2,831 | 3,448 | 4,710 |
| 目标点数 | 3,675.85 | 3,691.67 | 3,669.13 |
| 试采样误差（点） | −844.85 | −243.67 | +1,040.87 |
| 更新后边长（mm） | 204.502 | 198.252 | 246.871 |
| 正式采样点数 | 3,266 | 3,571 | 4,107 |

本帧 $S_k=20.3823\,\mathrm{m}$，时间间隔约 0.100092 s。试采样仍缺 243.67 点，但与上帧相比，缺口缩小了 601.18 点，误差变化率约为每秒 +6,006.28 点。由此得到 $K_p\approx3.5135\times10^{-5}$ 和 $K_d\approx3.8470\times10^{-7}$。

$$
L_{500}\approx\left(204.50234\underbrace{-8.56117}_{P}\underbrace{+2.31061}_{D}\right)\,\mathrm{mm}
=198.25178\,\mathrm{mm}
$$

D 项抵消了 P 项的部分收缩。用新边长从完整输入重新选点后，多保留了 123 点，绝对误差从 243.67 降到 120.67 点。第 501 帧以约 198.252 mm 试采样，上一误差仍用 −243.67 点。表内数值按显示精度四舍五入。

## 5. 实验方法与结果解读

### 5.1 这次对比覆盖了什么

| 项目 | 实验条件 |
|---|---|
| 数据 | 本机 `LIO-SLAM-ROS2/maps/nclt/ros2_bags/2012-04-29-humble/`，4,500 帧，首末扫描结束时间相差约 453.995 s |
| 数据输入 | `/nclt/velodyne_points` 和 `/nclt/imu`。逐点时间已经转成秒，`time_scale: 1.0`，保留 1.5～150 m，`filter_num: 1` |
| 前端 | 离线读取 rosbag2，同步到扫描结束时刻，调用 `LidarProcessing` 和 `KILO::process()`。两组逐帧核对时间戳、输入点数和状态 |
| 共同参数 | LIO，P2P 与 NDT 开启，第二阶段启用，最多迭代 3 次，地图体素 0.5 m |
| 原模式 | `voxel_grid_mode: 1`，边长 0.5 m，配额目标 3,000，过采样系数 1.5，本轮最高保留 4,500 点 |
| PD 模式 | 以 0.5 m 起步，边长范围 0.02～1.00 m。启用 PD 后绕过原有模式和配额，按机体系体素中心选点 |
| 计时 | 前端耗时取 `processing_time_ms`，覆盖前端计算，不含读取、后端、发布与界面渲染。降采样耗时取 `Downsampling` 计时器均值 |

**外参是本次对照的关键条件。** 此包在转换时调整过 IMU 坐标轴。直接沿用项目原始 NCLT 外参试跑时，两组在开始运动后都明显漂移，这两次试跑未计入统计。正式对照统一采用参考工程 `src/Location/SE3LIO/ros/ros2/config/nclt.yaml` 中的 `R_exts`、`t_exts`，分别写入临时配置的 `extrinsic_R`、`extrinsic_T`。项目的传感器外参未因此改写。

两组同时改变了边长策略、分格坐标系和代表点选择方式。表中的组间差异反映两套完整采样策略的表现。若要单独评估 PD 增益，可在相同的 PD 采样路径中将四个增益上下限同时设为零，让边长固定，再做配对回放。

### 5.2 点数是否更接近目标

以每帧的动态目标为基准，分别计算试采样和正式采样的平均绝对误差。两次计算共用同一组 $N_k^\star$。

$$
\operatorname{MAE}(N)=\frac{1}{4500}
\sum_{k=0}^{4499}\left|N_k-N_k^\star\right|
$$

试采样为 **556.42 点**，正式采样为 **403.18 点**。4,093 帧更接近目标，占 **90.96%**，另有 142 帧不变、265 帧偏差增大。4,500 帧的尺度、目标、误差变化率、两项增益和边长均用独立脚本复算通过。

**目标点数允许超出。** 第 3,704 帧试采样得到 5,163 点，目标为 4,000 点，边长从 0.939 m 增至上限 1.000 m，重采样仍保留 4,805 点。全程 198 帧触及边长上限，1,756 帧输出超过 4,000 点。`max_points` 只约束目标曲线，不能用它保证单帧算力上限。

### 5.3 更多点是否带来更多有效约束

PD 有 725 帧比原模式多留点。下面两段都增加了平均点数，匹配率的变化方向却相反。

| 帧号（含两端） | 原模式平均点数 | PD 平均点数 | 原模式平均匹配率 | PD 平均匹配率 |
|---|---:|---:|---:|---:|
| 250～499 | 3,275 | 3,928 | 79.83% | 68.93% |
| 500～749 | 3,294 | 3,829 | 88.55% | 89.21% |

以第 250～499 帧为例，原模式每帧平均匹配 2,584 个点，PD 模式平均匹配 2,704 个点，多约 120 个。由于每帧平均保留的总点数增加约 653 个，匹配率反而下降 10.90 个百分点。全段剔除初始化帧后，原模式与 PD 的平均有效匹配数分别为 3,469 和 2,952。

匹配率按最终阶段有效 P2P 点数与 NDT 观测块数之和除以正式采样点数计算。判断定位精度则需要参考轨迹或可复测的控制点。

**验证边界。** 本轮完成了 NCLT 离线前端对照、两套启动配置生成、CSV 字段检查和无窗口面板测试。MID360 与 NarrowWide 原始数据未参与完整回放。未测带后端回环的最终地图质量，也没有用真值计算绝对轨迹误差或相对位姿误差。

## 6. 参数、诊断与调试顺序

### 6.1 配置项

初始边长取自顶层 `voxel_grid_resolution`。其余控制项位于 `adaptive_voxelization` 下。可在相应传感器配置里调整参数，随后重新启动节点。`voxel_size` 单独控制地图分辨率。

| 配置键 | 两套配置的值 | 影响 |
|---|---|---|
| `window_size` | 5 | 平滑距离中位数。增大会减弱单帧变化，也会延迟对场景切换的响应 |
| `scale_threshold` | 30.0 m | 尺度达到该值后，目标点数取上限 |
| `setpoint_exponent` | 2 | 增大时，中间尺度的目标点数更接近上限 |
| `min_points`、`max_points` | 1,000、4,000 | 目标点数区间 |
| `min_leaf_size`、`max_leaf_size` | 见第 2 节 | 实际边长允许范围 |
| `error_sensitivity`、`error_rate_sensitivity` | 0.1、0.2 | 误差幅度达到目标的 10%、相邻误差差值达到目标的 20% 时，对应归一化比例达到 1 |
| `p_gain_min`、`p_gain_max` | $5\times10^{-6}$、$5\times10^{-5}$ | P 增益范围，单位为米每点 |
| `d_gain_min`、`d_gain_max` | $5\times10^{-8}$、$5\times10^{-7}$ | D 增益范围，单位为米秒每点 |

### 6.2 查看运行日志

`frontend_diagnostic_csv: true` 时，原模式输出 44 列，PD 模式在末尾追加下列 9 列。附件是由两组离线输出按帧号和时间戳对齐的对照表，使用中文列名。

| `frontend_diagnostics.csv` 字段 | 含义 |
|---|---|
| `voxel_probe_leaf_m`、`voxel_leaf_m` | 本帧试采样边长与更新后边长 |
| `voxel_probe_points` | 试采样点数。正式采样点数沿用 `down_points`，预处理后输入点数沿用 `raw_points` |
| `voxel_median_range_m`、`voxel_scale_m` | 本帧距离中位数与窗口均值 |
| `voxel_target_points` | 动态目标点数，保留小数参与计算 |
| `voxel_error_rate` | 试采样误差变化率，单位为点每秒 |
| `voxel_kp`、`voxel_kd` | 本帧实际使用的两项增益 |

### 6.3 现场调试建议

1. **先核对时间和外参。** 两种模式同时在起步后漂移时，先查逐点时间单位、扫描结束时间与 IMU 坐标轴。切换采样策略无法修复错误的传感器变换。
2. **再看边长是否触及上下限。** 如果长期卡在最小边长且点数不足，先查 `raw_points`、距离裁剪与隔点采样。如果长期卡在最大边长且点数过多，结合匹配率试验更大的上限。
3. **最后调增益。** 在同一段数据上一次只改一组参数。边长剧烈交替变化时，先排查异常短的帧间隔，再试着降低 D 增益上限。误差持续同号且边长未触限时，再小幅调整 P 增益。
4. **用目标设备复测。** 对 MID360 或 NarrowWide 的同一段记录分别运行原模式和 PD。比较有效匹配数、残差 P95、前端耗时 P95 与轨迹误差。两组分开执行并保持主机负载一致，再决定是否修改默认配置。

## 7. 源码定位与验证

以下路径相对 `kilo_map_ws/src/kilo-map/legkilo/`。

| 入口 | 核对内容 |
|---|---|
| `src/core/slam/frontend/adaptive_voxel_grid.h`、`.cc` | `AdaptiveVoxelConfig::read` 读取参数，`selectCenters` 选点，`updateLeaf` 计算增益与边长，`filter` 执行两次采样 |
| `src/core/slam/frontend/KILO.cc` | `initializeFromYaml` 选择采样器，`process` 在首帧初始化与 Stage-1 之前调用，`writeFrameDiagnosticCsv` 写诊断 |
| `src/common/voxel_grid.hpp` | `filterMedian` 与 `filterRandomPerVoxel` 两条原有采样路径 |
| `src/common/frontend_registration_result.h` | `AdaptiveVoxelStats` 以及匹配率定义 |
| `src/viewer/frontend_registration_panel.cc` | `update` 保存历史，`drawHistory` 绘制曲线 |
| `launch_ros2/adaptive_voxel.launch.py` | 选择传感器配置、启用 PD、创建本次运行配置 |
| `test/test_adaptive_voxel_grid.cc`、`test/test_frontend_registration_output.cc` | 选点与时间字段、反馈历史、边长限幅、配置切换、点云数量及无窗口显示测试 |

本次 **7 项 CTest 全部通过**。修改源码后，可在已有依赖的 ROS 2 工作区用以下命令重新构建并运行测试。

```bash
cd /home/x/workspace/austin_code/kilo_map_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-select legkilo --cmake-args -DLEGKILO_BUILD_TESTS=ON
source install/setup.bash
ctest --test-dir build/legkilo --output-on-failure
```

### 用附件复算关键指标

在本报告所在目录打开终端。以下命令只读取随文 CSV，使用 Python 标准库即可运行。

```bash
python3 - <<'PY'
import csv
from statistics import mean, quantiles

with open("examples/pd_voxel_nclt_20120429.csv", encoding="utf-8-sig") as f:
    rows = list(csv.DictReader(f))
assert len(rows) == 4500

def errors(key):
    return [abs(float(r[key]) - float(r["目标点数"])) for r in rows]

before, after = errors("试采样点数"), errors("PD采样点数")
print(f"平均绝对误差从 {mean(before):.2f} 降到 {mean(after):.2f} 点")
print(f"降幅 {1 - mean(after) / mean(before):.2%}")
print("更接近目标的帧数", sum(a < b for a, b in zip(after, before)))
for mode in ("原模式", "PD"):
    ratio = [float(r[mode + "匹配率"]) for r in rows if r[mode + "匹配率"]]
    ms = [float(r[mode + "前端耗时_ms"]) for r in rows]
    p95 = quantiles(ms, n=100, method="inclusive")[94]
    print(mode, f"平均匹配率 {mean(ratio):.2%}，平均耗时 {mean(ms):.2f} ms，P95 {p95:.2f} ms")
PY
```
