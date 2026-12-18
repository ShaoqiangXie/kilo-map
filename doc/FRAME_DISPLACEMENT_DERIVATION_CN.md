# kilo-map 每帧雷达位移的公式推导与处理流程

本文对应当前工作区的 `legkilo` 源码，以 ROS 2 默认启动 `mid360.py` 的 LIO 配置为主线，解释从原始点云和 IMU，到观测矩阵组装、两阶段滤波、逐帧位移和后端轨迹的完整计算链路。LO、足式 KILO 和气压高度在后文单独说明。

每帧处理结束后，滤波器保存当前 IMU 原点在世界系中的位置和姿态。相邻两帧的位置相减得到世界系位移；如果需要雷达原点的位移，还必须先加入外参杆臂。点到平面距离、NDT 残差和滤波器的一次位置修正都只是计算过程中的中间量。

阅读时可先看第 3 节的数据组装、第 12 节的一帧处理、第 13 节的最终位移；再按第 5 至 11 节补齐状态、预测、匹配与滤波求解的推导。第 14 节给出数值例子，第 15 至 16 节说明后端和其他传感器模式。

## 1 当前配置与整体流程

默认入口 [mid360.py](../legkilo/launch_ros2/mid360.py) 加载 [mid360_20261030.yaml](../legkilo/config/mid360_20261030.yaml)。与本次推导直接相关的参数如下。

| 参数 | 当前值 | 对计算的作用 |
| --- | --- | --- |
| `sensor_type` | `LIO` | 融合 LiDAR 和独立 IMU 话题 |
| `lidar_topic` / `imu_topic` | `/livox/lidar` / `/livox/imu` | 原始数据来源 |
| `lidar_type` | `3` | 使用带绝对 `timestamp` 的 PointCloud2 解析分支；硬件仍为 Livox |
| `time_scale` | `1e-9` | 将逐点绝对纳秒换成绝对秒 |
| `init_type` | `2` | 首帧利用 IMU 均值对齐重力 |
| `extrinsic_R` | 单位阵 | 雷达系旋转到 IMU 系 |
| `extrinsic_T` | `[-0.011, -0.02329, 0.04412]` m | 雷达原点在 IMU 系中的位置 |
| `p2plane_enable` / `ndt_enable` | `true` / `true` | 点到平面优先，失败后尝试 NDT |
| `ieskf_max_iterations` | `3` | 第二阶段最多迭代三次 |
| `imu_acc_meas_noise` / `imu_gyr_meas_noise` | `0.1` / `0.01` | 直接填进 IMU 观测协方差对角线 |
| `p2plane_kernel_threshold` / `ndt_kernel_threshold` | `3` / `5` | 白化残差的 Cauchy 核尺度 |
| `barometer_enable` | `false` | 当前主线不融合气压高度 |

**配置键需要以读取代码为准。** [KILO::initializeFromYaml](../legkilo/src/core/slam/frontend/KILO.cc#L282) 读取的开关是 `two_step_lidar_eskf`，默认 `true`。当前 YAML 写的是 `enable_second_step_eskf: true`，这个名字没有被该读取逻辑使用；两阶段实际因默认值开启。以后若只把 YAML 中的 `enable_second_step_eskf` 改成 `false`，不能据此认为第二阶段已关闭。

```mermaid
flowchart TD
    A[原始 PointCloud2] --> B[LidarProcessing 解析与距离过滤]
    B --> C[LidarScan 点云和扫描起止时间]
    D[原始 IMU] --> E[修正时间戳并写入 imu_cache]
    C --> F[syncPackage 组装 MeasGroup]
    E --> F
    F --> G[KILO process 体素降采样]
    G --> H{是否首帧}
    H -->|是| I[重力与陀螺偏置初始化并建立地图]
    H -->|否| J[按逐点时间分桶]
    J --> K[消费早于当前桶的 IMU并预测更新]
    K --> L[第一阶段 点云桶的预测和激光更新]
    L --> M{还有时间桶}
    M -->|是| K
    M -->|否| N[backpropagate 统一到参考机体系]
    N --> O[第二阶段 整帧重匹配与 IESKF]
    O --> P[更新高斯体素地图]
    I --> Q[读取当前 R 和 p]
    P --> Q
    Q --> R[发布 Odometry TF Path并送后端]
    Q --> S[与上一有效帧比较得到位移]
    R --> T[关键帧 子地图 回环 因子图]
```

第二阶段可以关闭。关闭时，第一阶段结束后直接更新地图和输出。

## 2 坐标系与符号

### 2.1 三个坐标系

| 符号 | 含义 | 代码对应 |
| --- | --- | --- |
| $L$ | LiDAR 测量坐标系 | 原始点云 |
| $I$ | IMU 或机体坐标系 | `cloud_body`；LIO 中以 IMU 为准 |
| $W$ | 初始化建立的局部世界坐标系 | ROS `camera_init` |
| $R$ | 将 IMU 系向量转到世界系的旋转 | `state_.rot_` |
| $p$ | IMU 原点在世界系的位置 | `state_.pos_` |
| $R_e,t_e$ | LiDAR 到 IMU 的固定外参 | `ext_rot_`, `ext_t_` |
| $s_i$ | 原始雷达点 | `pt_lidar` |
| $b_i$ | IMU 系中的点 | `gs_body.pt` |
| $y_i$ | 世界系中的点 | `gs_world.pt` |

一条点坐标变换链是：

$$
b_i=R_e s_i+t_e,\qquad y_i=R b_i+p=R(R_e s_i+t_e)+p
$$

第一式将雷达测量点变到 IMU 系，第二式用待估计的运动位姿将其放到地图中。外参固定，优化的是随时间改变的 $R,p$。

对应齐次变换为：

$$
T_{WI}=\begin{bmatrix}R&p\\0&1\end{bmatrix},\qquad
T_{IL}=\begin{bmatrix}R_e&t_e\\0&1\end{bmatrix},\qquad
T_{WL}=T_{WI}T_{IL}
$$

下标表示“右侧坐标系的量变到左侧坐标系”。因此 $T_{WI}$ 的平移是 IMU 原点位置，$T_{WL}$ 的平移才是雷达原点位置。

### 2.2 矩阵符号与残差约定

$[u]_\times$ 表示叉乘矩阵，满足 $[u]_\times v=u\times v$；`SKEW_SYM_MATRIX` 实现这个操作。$\operatorname{Exp}$ 将三维旋转向量变为旋转矩阵，$\operatorname{Log}$ 做反变换。$I_n$ 是 $n$ 维单位矩阵。

$P$ 是状态误差协方差；$\Sigma$ 表示点或地图特征的协方差；$V$ 表示最终观测噪声协方差。文中用 $V$ 避免把观测协方差与旋转 $R$ 混淆。代码的 `pt_R`、`ki_R` 保存的是 $V$ 的对角元素。

全文统一采用：几何误差为 $e(x)$，目标为零，交给滤波器的创新为 $z=-e(x)$，雅可比为 $H=\partial e/\partial\delta x$。于是需要求解的线性关系是：

$$
H\delta x\approx z
$$

这解释了代码中 `knn_res.r = -d / std`，但 `knn_res.J` 仍是正向几何误差的导数。不能把 `J` 当成负创新 `r` 的导数，再额外取一次负号。

## 3 原始数据在哪里组装

### 3.1 传感器包的组装

数据结构见 [sensor_types.hpp](../legkilo/src/common/sensor_types.hpp)，主要字段如下。

```cpp
LidarScan {
    double lidar_begin_time_;
    double lidar_end_time_;
    CloudPtr cloud_;
};
MeasGroup {
    LidarScan lidar_scan_;
    deque<ImuMsgPtr> imus_;
    deque<KinImuMeas> kin_imus_;
};
```

ROS 2 的接收与同步代码位于 [ros_interface.cc](../legkilo/src/interface/ros2/ros_interface.cc)。

| 位置 | 输入 | 输出或修改的数据 |
| --- | --- | --- |
| `lidarCallBack()`，约 256 行 | PointCloud2 | 调用 `LidarProcessing::processing()`，将 `LidarScan` 放入 `lidar_cache_` |
| `imuCallBack()`，约 327 行 | Imu | 修正时间戳，将消息放入 `imu_cache_` |
| `syncPackage()`，约 403 行 | 两个缓存队列 | 取出一个扫描，组装 `measure_` 即 `MeasGroup` |
| `run()`，约 522 行 | `measure_` | 调用 `kilo_->process(measure_)` |

IMU 时间戳修正是：

$$
t_j^{\mathrm{imu}}=t_j^{\mathrm{raw}}+\Delta t_{\mathrm{imu}}
$$

$\Delta t_{\mathrm{imu}}$ 对应 `imu_time_offset`，单位秒。该配置加在 IMU 时间上，符号方向不能反用。

LIO 同步时，`syncPackage()` 等待缓存里最新 IMU 的时间至少覆盖扫描末尾，再从队首取出不晚于扫描结束时间的可取样本。循环外层使用严格 `<`，因此恰好等于末尾时间的首个样本也可能留在缓存。它不会把 IMU 插值成一条与雷达同频的消息，也没有把 IMU 重新采样到每个激光点。

这个包可能包含早于本扫描起点的 IMU，因为同步依据是队列消费进度和扫描结束时间，没有以 `begin_time` 再裁一次。LO 模式只取雷达；KILO 模式以同样方式取 `kin_imu_cache_`。

### 3.2 激光观测矩阵的组装

匹配函数先为每个有效点生成一个 `KNearestRes`，然后 [KILO.cc](../legkilo/src/core/slam/frontend/KILO.cc) 中的两个函数堆叠矩阵：

- `predictUpdatePoint()`，约 565 行：组装当前时间桶的 `ObsShared`，调用 `ESKF::updateByPoints()`。
- `predictUpdateCloud()`，约 724 行：组装整帧本次迭代的 `ObsShared`，调用 `ESKF::updateByCloud()`。

`ObsShared` 定义于 [eskf.h](../legkilo/src/core/slam/frontend/eskf.h#L60)。有 $N_P$ 个点到平面匹配、$N_N$ 个 NDT 匹配时：

$$
M=N_P+3N_N,\qquad
\texttt{pt\_h}\in\mathbb R^{M\times6},\quad
\texttt{pt\_z}\in\mathbb R^M,\quad
\texttt{pt\_R}\in\mathbb R^M
$$

每个平面约束占一行；每个 NDT 约束占三行。匹配点数量是 $N_P+N_N$，观测维数是 $M$，两者不能混用。第 10 节给出完整矩阵堆叠示例。

### 3.3 输出数据的组装

`KILO::process()` 末尾组装 `ProcessResult` 的 `cloud_world`、`cloud_body`、`cloud_lidar` 和匹配统计。位姿本身保存在 `ESKF::state_` 中，接口随后通过 `getRotImu()`、`getPosImu()` 读取，再组装 `/Odometry`、TF 和后端入队数据。

## 4 时间戳与降采样

### 4.1 逐点时间

当前类型 3 分支 [hesaiHandler](../legkilo/src/preprocess/lidar_processing.cc#L160) 读取绝对逐点时间戳。设原始字段为 $\tau_i$，缩放因子为 $c$：

$$
t_i=c\tau_i,\qquad
t_b=\min_i t_i,\qquad t_{\mathrm{end}}=\max_i t_i
$$

当前 $c=10^{-9}$。因为 $t_i$ 已经是绝对秒，该分支不再加消息头时间。Velodyne、Ouster 等使用相对时间的分支会有不同的组装方式。

代码复用 PCL 的 `curvature` 存相对时间，并量化到 2 ms：

$$
\Delta t_i=\frac{\operatorname{round}(500(t_i-t_b))}{500},\qquad
\widehat t_i=t_b+\Delta t_i
$$

第一阶段按 $\widehat t_i$ 排序，相同时间归为一个桶。这里的 `curvature` 表示时间，不能按曲率理解。四舍五入本身有至多约 1 ms 的量化误差，另有浮点存储误差。

### 4.2 点的筛选

预处理按 `filter_num` 隔点保留，并用点到原点距离的平方做范围判断：

$$
r_i^2=x_i^2+y_i^2+z_i^2
$$

该值用于与最小、最大测距的平方比较，避免逐点开平方。随后 `VoxelGrid::filter()` 在空间体素内选取原始点，不对不同时间点求坐标和时间的平均。

当前 `voxel_grid_mode: 1` 是每体素配额模式。若有效父体素数为 $N_v$，目标点数为 $N_t$，超额系数为 $\eta$，每体素配额约为：

$$
K=\max\left(1,\left\lfloor\frac{N_t\eta}{N_v}\right\rfloor\right)
$$

每个体素按组内下标间隔选至多 $K$ 个点；总数过多时再随机裁到 $\lceil\eta N_t\rceil$。因此 `target_num` 不是输出点数必须等于它的保证。对应 [voxel_grid.hpp](../legkilo/src/common/voxel_grid.hpp)。

### 4.3 输出时间与状态时间的区别

`process()` 主循环只推进到最后一个保留点的桶时刻，没有在循环后再统一预测到原始 $t_{\mathrm{end}}$，也没有消费包中剩余的 IMU。第二阶段只校正当前状态，不额外推进时间。

因此，后续帧实际参考时刻通常是最后保留点的量化时刻 $\widehat t_{\mathrm{last}}$；ROS 发布时仍打 `lidar_end_time_`，即原始 $t_{\mathrm{end}}$。距离过滤、降采样和量化会使二者不同。首帧则直接把预测和更新时间设成 $t_{\mathrm{end}}$。

未消费的 `measure.imus_` 会在下一包同步时被 `clear()`；当前逻辑没有把它们送回 `imu_cache_`。分析 `imu_remaining_num` 时应按这个实际行为理解。

## 5 滤波器估计的状态与初始化

### 5.1 24 维误差状态

名义状态位于 [State.h](../legkilo/src/core/slam/frontend/State.h)，排列为：

$$
x=(R,p,v,b_a,b_\omega,g,a,\omega)
$$

$$
\delta x=
\begin{bmatrix}
\delta\theta^T&\delta p^T&\delta v^T&\delta b_a^T&
\delta b_\omega^T&\delta g^T&\delta a^T&\delta\omega^T
\end{bmatrix}^T\in\mathbb R^{24}
$$

| C++ 索引 | 变量 | 意义与单位 |
| --- | --- | --- |
| `[0,3)` | $\delta\theta$ | 姿态的小旋转，rad，右扰动 |
| `[3,6)` | $\delta p$ | 世界系位置误差，m |
| `[6,9)` | $\delta v$ | 世界系速度误差，m/s |
| `[9,12)` | $\delta b_a$ | 加速度计偏置误差，m/s² |
| `[12,15)` | $\delta b_\omega$ | 陀螺偏置误差，rad/s |
| `[15,18)` | $\delta g$ | 世界系重力误差，m/s² |
| `[18,21)` | $\delta a$ | IMU 系比力状态误差，m/s² |
| `[21,24)` | $\delta\omega$ | IMU 系角速度状态误差，rad/s |

这里 $a$ 对应 `imu_a_`，是扣除偏置意义下的比力状态；静止时一般仍有约一个重力大小的读数。世界系运动加速度是 $Ra+g$。$a,\omega$ 本身也参与估计，原始 IMU 作为观测修正它们。

### 5.2 修正量怎样加入状态

`State::operator+=()` 对姿态使用右乘，对欧氏向量直接相加：

$$
R^+=R\operatorname{Exp}(\delta\theta),\qquad
p^+=p+\delta p,\qquad v^+=v+\delta v
$$

偏置、重力、比力和角速度也分别加上对应误差块。这个操作叫 $x\boxplus\delta x$。$\delta\theta$ 是三维旋转向量，不能直接给旋转矩阵逐元素加法。

### 5.3 首帧重力与偏置

[StateInitialByImu::ingest](../legkilo/src/preprocess/state_initial.hpp) 用首个有效包中 IMU 的均值初始化。对 $N$ 个样本：

$$
\bar a=\frac1N\sum_{j=1}^N a_j^{\mathrm{raw}},\qquad
\bar\omega=\frac1N\sum_{j=1}^N\omega_j^{\mathrm{raw}}
$$

均值在代码中用 $\bar a_N=\bar a_{N-1}+(a_N-\bar a_{N-1})/N$ 递推，角速度同理。静止假设下，真实角速度近零，所以：

$$
b_{\omega,0}=\bar\omega,\qquad
a_{\mathrm{norm}}=\|\bar a\|
$$

`init_type: 2` 取世界重力 $g_0=(0,0,-g_c)^T$，其中 $g_c=9.81$，并求一个旋转满足：

$$
R_0\left(-\frac{\bar a}{\|\bar a\|}\right)=
\begin{bmatrix}0&0&-1\end{bmatrix}^T
$$

负号来自静止时加速度计的比力与重力相反。代码通过 `Quaterniond::FromTwoVectors()` 求最小对齐旋转；重力只能确定倾斜方向，不能提供绝对航向。

`init_type: 1` 则取 $R_0=I_3$，并设 $g_0=-g_c\bar a/\|\bar a\|$。前者使世界竖直轴对齐重力，后者保留初始机体轴方向。

`process()` 首帧显式写入 $R_0,g_0,b_{\omega,0}$ 和 $P_0=10^{-6}I_{24}$，位置、速度及其余状态保持构造初值。然后将首帧点云放入地图，不执行两阶段匹配。当前 `process()` 调用一次 `ingest()` 后就初始化，没有等待更长静止窗口或调用 `isReady()` 来积累多帧。

## 6 预测公式如何推导

实现对应 [eskf.cc](../legkilo/src/core/slam/frontend/eskf.cc#L37) 的 `getFunctionfInertial()`、`getFxInertial()` 和 `predict()`。

### 6.1 连续运动方程

IMU 系的角速度驱动旋转；世界系速度驱动位置；比力旋转到世界系后加重力得到运动加速度：

$$
\dot R=R[\omega]_\times,\qquad
\dot p=v,\qquad
\dot v=Ra+g
$$

静止时若姿态和比力正确，应有 $Ra+g\approx0$。这也是重力初始化与加速度尺度必须一致的原因。

### 6.2 代码中的离散预测

在一个时间步长 $\Delta t$ 内采用当前状态作一阶积分：

$$
R^-=R\operatorname{Exp}(\omega\Delta t),\qquad
p^-=p+v\Delta t,\qquad
v^-=v+(Ra+g)\Delta t
$$

右侧使用更新前的状态。代码先计算整个增量向量，再统一 `state_ += ...`，因此位置本步使用旧速度。这里没有显式的 $\tfrac12(Ra+g)\Delta t^2$ 位置项，不能将该项写成当前实现已有的公式。

偏置、重力、$a$、$\omega$ 在预测时的名义值保持不变，噪声通过协方差增长体现。

### 6.3 状态转移雅可比

先对速度中的 $Ra$ 做右扰动展开：

$$
R\operatorname{Exp}(\delta\theta)(a+\delta a)
\approx Ra-R[a]_\times\delta\theta+R\delta a
$$

这个式子使用 $\operatorname{Exp}(\delta\theta)\approx I+[\delta\theta]_\times$，以及 $\delta\theta\times a=-[a]_\times\delta\theta$。因此速度误差满足：

$$
\delta\dot v=-R[a]_\times\delta\theta+R\delta a+\delta g,
\qquad \delta\dot p=\delta v
$$

右扰动的姿态误差动力学一阶形式为：

$$
\delta\dot\theta\approx-[\omega]_\times\delta\theta+\delta\omega
$$

将上述式子离散化，代码的 $F\in\mathbb R^{24\times24}$ 从单位阵开始，替换或填充下列块：

$$
\begin{aligned}
F_{\theta\theta}&=\operatorname{Exp}(-\omega\Delta t),&
F_{\theta\omega}&=\Delta t I_3,\\
F_{pv}&=\Delta t I_3,&
F_{v\theta}&=-\Delta t R[a]_\times,\\
F_{vg}&=\Delta t I_3,&
F_{va}&=\Delta t R.
\end{aligned}
$$

例如 $F_{pv}$ 表示“速度误差经过一段时间后变成位置误差”；$F_{v\theta}$ 表示“倾斜误差把比力投错方向，进而引起速度误差”。这些非对角块也会建立不同状态之间的互协方差，使激光能够间接修正速度和偏置。

### 6.4 协方差预测

对线性误差传播 $\delta x^-=F\delta x+\Delta t n$，若过程噪声 $n$ 与原误差独立且协方差为 $Q$，有：

$$
P^-=FPF^T+\Delta t^2Q
$$

这就是代码实际使用的公式。LIO 中 $Q$ 的非零对角块对应 $v,b_a,b_\omega,a,\omega$；$g$ 没有直接过程噪声块。`*_process_cov` 直接填进这些块，不在此处再平方。

`dt² Q` 是当前离散噪声参数化，不能直接把 $Q$ 当成连续时间白噪声谱密度并认为两者相同。连续模型的一般离散化应计算 $Q_d=\int_0^{\Delta t}\Phi(\tau)GQ_cG^T\Phi(\tau)^T\,d\tau$；当前实现没有计算这个积分。

### 6.5 两个时间基准

[KILO::eskfPredict](../legkilo/src/core/slam/frontend/KILO.cc#L523) 先传播协方差，再传播状态，分别使用：

$$
\Delta t_P=t-\texttt{last\_state\_update\_time\_},\qquad
\Delta t_x=t-\texttt{last\_state\_predict\_time\_}
$$

对应调用是 `predict(dt_P, input, false, true)` 和 `predict(dt_x, input, true, false)`。因此一个函数调用里并没有把名义状态推进两次。

`last_state_predict_time_` 每次预测都会刷新；`last_state_update_time_` 只在 IMU 或激光真正更新后刷新。如果连续多个桶没有匹配、其间也没有 IMU 更新，代码会多次以尚未刷新的更新时间计算协方差跨度，而 $P$ 已在前次调用改变。它不能被解释为严格的、互不重叠时间区间上的一次标准协方差传播。

## 7 IMU 如何修正滤波器

IMU 观测在 [KILO::predictUpdateImu](../legkilo/src/core/slam/frontend/KILO.cc#L885) 组装；增益在 [ESKF::updateByImu](../legkilo/src/core/slam/frontend/eskf.cc#L290) 计算。

### 7.1 原始加速度的尺度

代码利用首帧静止均值模长，把原始加速度缩放到重力常数对应的量级：

$$
\widetilde a_m=\frac{g_c}{a_{\mathrm{norm}}}a_m^{\mathrm{raw}}
$$

如果原始静止读数已经约为 9.81，比例接近 1；如果约为 1，比例接近 9.81。这个单一比例是初始化尺度归一化，不能替代完整的加速度计标定。

### 7.2 观测模型与创新

IMU 给出的观测模型是：

$$
\widetilde a_m=a+b_a+\nu_a,\qquad
\omega_m=\omega+b_\omega+\nu_\omega
$$

$\nu_a,\nu_\omega$ 是测量噪声。用测量减去当前模型预测，得到六维创新：

$$
z_{\mathrm{imu}}=
\begin{bmatrix}
\widetilde a_m-a-b_a\\
\omega_m-\omega-b_\omega
\end{bmatrix}
$$

IMU 观测对偏置块和 $a,\omega$ 块的导数都是单位阵：

$$
H_{\mathrm{imu}}[:,9{:}15]=I_6,\qquad
H_{\mathrm{imu}}[:,18{:}24]=I_6
$$

其余列为零，这里的区间采用 C++ 左闭右开索引。观测噪声为：

$$
V_{\mathrm{imu}}=
\operatorname{diag}(q_a,q_a,q_a,q_\omega,q_\omega,q_\omega)
$$

$q_a,q_\omega$ 是配置的 `imu_acc_meas_noise` 和 `imu_gyr_meas_noise`，在本实现中作为方差项直接使用，不是读入后再平方的标准差。

### 7.3 卡尔曼更新

先把状态预测到该 IMU 时间，再执行：

$$
K=PH_{\mathrm{imu}}^T
\left(H_{\mathrm{imu}}PH_{\mathrm{imu}}^T+V_{\mathrm{imu}}\right)^{-1},\qquad
\delta x=Kz_{\mathrm{imu}}
$$

$$
x^+=x\boxplus\delta x,\qquad
P^+=P-KH_{\mathrm{imu}}P
$$

创新表示当前状态与实际读数不一致的程度；增益用当前状态不确定性和测量噪声，决定修正应有多大。代码利用 $H_{\mathrm{imu}}$ 的稀疏性，把 $PH^T$ 写成两组协方差列块相加，数学意义仍是上述公式。

## 8 地图特征与点的不确定性从哪里来

### 8.1 高斯体素地图

地图由之前已处理帧的世界系点建立。父体素索引为：

$$
k(y)=\left\lfloor\frac{y}{s_v}\right\rfloor
$$

其中除法与向下取整逐坐标执行，$s_v$ 对应 `voxel_size`。每个父体素同时维护一个平面和一个可选的 $2\times2\times2$ 子体素网格。代码实际 `SubGrid::kDim=2`，部分旧注释中的 $3\times3\times3$ 与常量不符。

### 8.2 平面拟合

对于体素内 $N$ 个地图点 $y_j$，中心和空间分布协方差为：

$$
q=\frac1N\sum_jy_j,\qquad
A=\frac1N\sum_jy_jy_j^T-qq^T
$$

$A$ 描述点在体素中的几何分布，不等于某一个点的测量噪声。对称化后做特征分解：

$$
A=U\operatorname{diag}(\lambda_0,\lambda_1,\lambda_2)U^T,
\qquad \lambda_0\le\lambda_1\le\lambda_2
$$

若点接近平面，法向方向最薄，所以取 $n=U[:,0]$。代码接受平面的条件是：

$$
\frac{\lambda_0}{\lambda_0+\lambda_1+\lambda_2+10^{-6}}
\le\texttt{planar\_ratio},\qquad
\lambda_0\le\texttt{planar\_thickness}^2
$$

第一个条件衡量相对扁平程度，第二个限制绝对厚度。实现位于 [Plane::fit](../legkilo/src/core/slam/frontend/gaussian_voxel_map.cc#L119)，首次至少 5 点拟合，随后通常每新增 2 点重拟合一次；超过点数上限后冻结。

### 8.3 法向与中心也有协方差

地图点自身有噪声，因此拟合得到的 $n,q$ 也不完全确定。设地图点 $y_j$ 的噪声协方差为 $\Sigma_j$，暂按各点独立作一阶传播。中心的导数是 $I_3/N$。

对最小特征向量求微分，将 $An=\lambda_0 n$ 左乘其他特征向量，可以得到：

$$
\delta n=\sum_{m=1}^2u_m
\frac{u_m^T(\delta A)n}{\lambda_0-\lambda_m}
$$

它说明：如果两个特征值过于接近，法向对点噪声会更敏感。令 $d_j=y_j-q$，单点扰动引起 $\delta A=(\delta y_jd_j^T+d_j\delta y_j^T)/N$。定义：

$$
F_m=\frac{u_mn^T+nu_m^T}{N(\lambda_0-\lambda_m)},\qquad
D_j=\sum_{m=1}^2u_m d_j^TF_m
$$

则 $\delta n=D_j\delta y_j$。平面参数的联合协方差为：

$$
\Sigma_{nq}=
\sum_j
\begin{bmatrix}D_j\\I_3/N\end{bmatrix}
\Sigma_j
\begin{bmatrix}D_j\\I_3/N\end{bmatrix}^{T}
$$

该 $6\times6$ 矩阵包含法向协方差、中心协方差及二者的互协方差，对应 `plane.cov_nq`。[PlaneCovAccumulator](../legkilo/src/core/slam/frontend/voxel_map_utils.hpp#L48) 用增量统计代数展开计算同类一阶传播，不保存全部历史点；分母过小时相应 $F_m$ 被置零。

### 8.4 NDT 子体素的统计

每个子体素维护点数、中心 $\mu$、空间分布协方差 $C$ 和点噪声累加和。加入新点 $y$ 时：

$$
\delta=y-\mu_N,\qquad
\mu_{N+1}=\mu_N+\frac{\delta}{N+1}
$$

$$
C_{N+1}=\frac{N}{N+1}C_N+
\frac{\delta(y-\mu_{N+1})^T}{N+1}
$$

第一式更新中心，第二式是人口协方差的稳定增量更新。首点的协方差还会加入微小对角扰动。噪声累加和单独维护，用于后面组装 NDT 总协方差。

### 8.5 单点测距与测角噪声

设雷达点 $s$ 的距离为 $d=\|s\|$，单位视线方向为 $u=s/d$。测距误差沿 $u$，测角误差在垂直于 $u$ 的两个方向产生约 $d\delta\alpha$ 的横向误差。各向同性测角模型可写成：

$$
\Sigma_L=
\sigma_d^2uu^T+d^2\sigma_\alpha^2(I_3-uu^T)
$$

其中 $\sigma_d=\texttt{dept\_err}$，$\sigma_\alpha=\texttt{beam\_err}\cdot\pi/180$。当前参数分别为 0.04 m 和 0.1°。距离越远，同样的角度误差对应越大的横向位置误差。

[calculatePointMeasureCov](../legkilo/src/core/slam/frontend/voxel_map_utils.hpp#L279) 通过构造两个正交切向基向量实现等价公式。变到 IMU 系后：

$$
\Sigma_I=R_e\Sigma_LR_e^T
$$

平移外参不改变点误差向量的协方差；当前实现没有另外估计外参本身的不确定性。

### 8.6 世界系点的协方差

对 $y=Rb+p$ 作一阶扰动：

$$
\delta y=-R[b]_\times\delta\theta+R\delta b+\delta p
$$

若只保留各块自身的协方差，得到代码实际使用的近似：

$$
\Sigma_W=R\Sigma_IR^T+
R[b]_\times P_{\theta\theta}(R[b]_\times)^T+P_{pp}
$$

第一项来自点测量，第二项来自旋转误差，第三项来自位置误差。对应 [computeWorldPointCov](../legkilo/src/core/slam/frontend/KILO.cc#L428)。后两项由 `use_state_covariance_for_lidar_points` 控制，默认开启。

完整传播还会含姿态与位置互协方差的交叉项；当前函数没有加入这些项，也没有建模各地图点之间共享位姿误差的相关性。因此上述公式是实现采用的近似。

## 9 从匹配构造残差和雅可比

### 9.1 点坐标对位姿的雅可比

令机体系点 $b_i$ 固定，右扰动后：

$$
y_i(\delta\theta,\delta p)
=R\operatorname{Exp}(\delta\theta)b_i+p+\delta p
\approx y_i-R[b_i]_\times\delta\theta+\delta p
$$

所以点坐标对六维位姿误差的雅可比是：

$$
G_i=\frac{\partial y_i}{\partial(\delta\theta,\delta p)}
=\begin{bmatrix}-R[b_i]_\times&I_3\end{bmatrix}
$$

$G_i$ 为 $3\times6$，前半部分表达旋转如何移动点，后半部分表达平移如何移动点。平面和 NDT 都由这个几何关系继续推导。

### 9.2 点到平面的距离

地图候选平面由单位法向 $n$ 和中心 $q$ 定义，平面上的点满足 $n^T(y-q)=0$。当前点的几何误差为：

$$
e_P=n^T(y_i-q)
$$

$e_P$ 是带符号距离，单位米。将上一节的 $\delta y_i$ 代入：

$$
e_P(x\boxplus\delta x)\approx e_P+
\begin{bmatrix}-n^TR[b_i]_\times&n^T\end{bmatrix}
\begin{bmatrix}\delta\theta\\\delta p\end{bmatrix}
$$

平面约束只惩罚法向距离：沿平面切向滑动时一阶距离不变，所以单个平面不能约束所有平移方向。

### 9.3 平面匹配的门限与最终方差

对平面参数 $[n;q]$ 和世界系点分别求导：

$$
J_{nq}=\begin{bmatrix}(y_i-q)^T&-n^T\end{bmatrix},\qquad J_y=n^T
$$

由此计算用于匹配门限的方差：

$$
\sigma_{\mathrm{plane}}^2=J_{nq}\Sigma_{nq}J_{nq}^T,\qquad
\sigma_{\mathrm{gate}}^2=\sigma_{\mathrm{plane}}^2+n^T\Sigma_Wn
$$

若 $e_P^2>9\sigma_{\mathrm{gate}}^2$ 则丢弃候选。这是标量高斯模型下的 3σ 门限。通过门限的候选按一维高斯密度评分：

$$
\operatorname{score}=\frac{1}{\sqrt{2\pi\sigma_{\mathrm{gate}}^2}}
\exp\left(-\frac{e_P^2}{2\sigma_{\mathrm{gate}}^2}\right)
$$

代码使用微小方差下限计算评分，并选评分最大的平面。**最终观测归一化使用另一份方差**：

$$
v_P=\beta_P\left(\sigma_{\mathrm{plane}}^2+
n^TR\Sigma_IR^Tn\right)+\varepsilon_P
$$

这里使用机体系点测量协方差旋转后的项，没有把当前点的状态位置、姿态不确定性再直接加一次。两阶段 $\beta_P=1$；第一阶段 $\varepsilon_P=10^{-2}$，第二阶段为 $10^{-3}$，均是方差项。

最终传给滤波器的创新和雅可比为：

$$
z_P=-\frac{e_P}{\sqrt{v_P}},\qquad
H_P=\frac{1}{\sqrt{v_P}}
\begin{bmatrix}-n^TR[b_i]_\times&n^T\end{bmatrix}
$$

除以标准差称为白化，使“几厘米的误差”变成“相对噪声有多大”的无量纲误差。匹配和白化实现见 [buildPoint2PlaneResidual](../legkilo/src/core/slam/frontend/gaussian_voxel_map.cc#L317)。

### 9.4 NDT 的三维误差

如果点没有得到有效平面匹配，且启用 NDT，则在邻域父体素内遍历有效子体素。每个子体素给出分布中心 $\mu$、空间协方差 $C$ 和平均点噪声 $\bar\Sigma$：

$$
e_N=y_i-\mu,\qquad
S_0=C+\bar\Sigma+R\Sigma_IR^T
$$

$e_N$ 是三维位移误差；$S_0$ 合并地图的几何分布、累积点噪声的平均值和当前点测量噪声。$\bar\Sigma=\texttt{noise\_sum}/N$，它不是中心均值的协方差 $C/N$。

代码要求子体素点数至少为 `ndt_min_points`，且：

$$
\|e_N\|^2\le(0.5s_v)^2
$$

即匹配点距分布中心不超过半个父体素边长。满足条件的候选中选欧氏距离最近者。

为避免协方差奇异，先对 $S_0$ 对称化、加 `jitter`，再限制特征值下限和条件数：

$$
\lambda_j'=
\max\left(\lambda_j,\varepsilon_{\mathrm{eig}},
\varepsilon_{\mathrm{jitter}},\lambda_{\max}/\kappa_{\max}\right)
$$

上式对应启用特征值正则化且条件数上限大于 1 的默认分支。重建正则矩阵后，再形成最终协方差：

$$
S=\beta_N\operatorname{regularize}(S_0)+\varepsilon_NI_3
$$

两个阶段都用 $\beta_N=10$、$\varepsilon_N=10^{-2}$。对 $S$ 做 Cholesky 分解 $S=LL^T$，得到：

$$
z_N=-L^{-1}e_N,\qquad H_N=L^{-1}G_i
$$

因此 $\|z_N\|^2=e_N^TS^{-1}e_N$，即三维马氏距离的平方：同样的位移，在不确定性更小的方向上会受到更大惩罚。

实现见 [buildNdtResidual](../legkilo/src/core/slam/frontend/gaussian_voxel_map.cc#L413)，实际用下三角 `Ltri.solve()`，无需显式求逆。它是点到高斯分布的约束，不是把两帧点逐个一一对应后求平均位移。

### 9.5 匹配时固定的量

每次线性化把当前选中的平面或子体素、白化尺度视为固定，计算上述雅可比；没有继续对匹配选择和协方差关于状态的依赖求导。第二阶段下一次迭代会重新变换点、重新匹配并重新计算尺度。

## 10 残差如何堆成可求解的数据

### 10.1 鲁棒权重

白化不能消除所有错配，因此两个阶段都对每个匹配块使用 Cauchy 核。设一个匹配的白化创新为 $z_i$，核尺度为 $c$：

$$
s_i=z_i^Tz_i,\qquad
w_i=\frac{1}{1+s_i/c^2},\qquad
\widetilde w_i=\max(w_i,10^{-6})
$$

平面创新是一维，$s_i$ 就是标量平方；NDT 是三维，$s_i$ 是三个分量的平方和。残差越大，权重越小。对应 [CauchyKernel](../legkilo/src/common/kernel.hpp) 和 [robustVarianceScale](../legkilo/src/core/slam/frontend/KILO.cc#L37)。

代码保留白化后的 $z_i,H_i$，把最终观测方差设置为权重的倒数：

$$
V_i=\frac{1}{\widetilde w_i}I_{d_i},\qquad
d_i=\begin{cases}1&\text{平面}\\3&\text{NDT}\end{cases}
$$

因此 $H_i^TV_i^{-1}H_i=\widetilde w_iH_i^TH_i$。这与给 $z_i,H_i$ 同时乘 $\sqrt{\widetilde w_i}$、然后用单位观测协方差等价，但代码采用前一种组装方式。

### 10.2 一个明确的堆叠例子

假设有两个平面匹配和一个 NDT 匹配，它们构成五行观测：

$$
z=\begin{bmatrix}z_{P1}\\z_{P2}\\z_{N1}\end{bmatrix}\in\mathbb R^5,
\qquad
H=\begin{bmatrix}H_{P1}\\H_{P2}\\H_{N1}\end{bmatrix}\in\mathbb R^{5\times6}
$$

$$
V=\operatorname{diag}\left(
\widetilde w_{P1}^{-1},\widetilde w_{P2}^{-1},
\widetilde w_{N1}^{-1},\widetilde w_{N1}^{-1},\widetilde w_{N1}^{-1}
\right)
$$

在 `predictUpdatePoint()` 中先填完全部平面行，再填全部 NDT 块；整帧更新同样先筛选有效结果，再连续堆叠。单点先尝试平面，失败后才尝试 NDT，所以不会同时贡献这两类约束。

代码逐项对应：

```cpp
obs_shared.pt_h.row(row) = plane_result.J;
obs_shared.pt_z(row) = plane_result.r(0);
obs_shared.pt_R(row) = 1.0 / max(plane_weight, 1e-6);

obs_shared.pt_h.block<3, 6>(row, 0) = ndt_result.J;
obs_shared.pt_z.segment<3>(row) = ndt_result.r;
obs_shared.pt_R.segment<3>(row).setConstant(1.0 / max(ndt_weight, 1e-6));
```

`pt_R` 只存对角线，求解时通过 `.asDiagonal()` 或对角加法使用，没有为每一帧长期存一整个稠密 $M\times M$ 的 $V$。

### 10.3 六列观测如何更新 24 维状态

激光直接依赖的只有姿态和位置。完整状态雅可比是：

$$
\overline H=\begin{bmatrix}H&0_{M\times18}\end{bmatrix}
\in\mathbb R^{M\times24}
$$

实现中只保存非零的前六列。$P$ 仍是完整的 $24\times24$；所以增益 $K$ 为 $24\times M$，得到的 $\delta x$ 仍有 24 个分量。例如速度修正通过 $P_{v,\theta}$、$P_{v,p}$ 等互协方差获得，并不要求激光观测矩阵中直接出现速度列。

## 11 从误差最小化推导卡尔曼增益

### 11.1 目标函数

把当前预测误差看作零均值高斯先验，协方差为 $P$。白化且鲁棒降权后的线性观测为 $z\approx\overline H\delta x+\nu$，噪声协方差为 $V$。一次线性化的最大后验估计等价于最小化：

$$
J(\delta x)=
\frac12\delta x^TP^{-1}\delta x+
\frac12(z-\overline H\delta x)^TV^{-1}(z-\overline H\delta x)
$$

第一项限制修正不要过度偏离预测，第二项要求修正后尽量消除激光误差。每项都按自身不确定性加权。

### 11.2 求导得到线性方程

对 $\delta x$ 求导并置零：

$$
P^{-1}\delta x-\overline H^TV^{-1}(z-\overline H\delta x)=0
$$

整理后得到正规方程：

$$
\left(P^{-1}+\overline H^TV^{-1}\overline H\right)\delta x
=\overline H^TV^{-1}z
$$

左侧矩阵表示“先验信息加观测信息”，右侧表示“当前观测要求沿哪个状态方向修正”。由此：

$$
K=\left(P^{-1}+\overline H^TV^{-1}\overline H\right)^{-1}
\overline H^TV^{-1},\qquad
\delta x=Kz
$$

这是代码大观测分支和第二阶段使用的信息形式。它与通常的卡尔曼形式等价：

$$
K=P\overline H^T
\left(\overline HP\overline H^T+V\right)^{-1}
$$

平面/NDT 数量较多时，信息形式只需处理 $24\times24$ 的核心矩阵，避免求逆大的 $M\times M$ 矩阵。因为 $\overline H$ 只有前六列非零，代码仅在 $P^{-1}$ 的左上 $6\times6$ 块加上 $H^TV^{-1}H$。

### 11.3 位置最终怎样改变

求得增量后取出旋转与位置块：

$$
\delta\theta=\delta x[0{:}3],\qquad
\delta p=\delta x[3{:}6]
$$

再通过 `State::operator+=()` 执行：

$$
R^+=R^-\operatorname{Exp}(\delta\theta),\qquad
p^+=p^-+\delta p
$$

**当前位置由运动预测得到，再由所有匹配约束联合修正。** 既没有将每个点的残差直接当成机器人的位移，也没有对所有点的位移取平均。

### 11.4 后验协方差

代码使用简化更新：

$$
P^+=P-K\overline HP
$$

在理想线性高斯运算下，它与后验信息矩阵求逆相符。当前实现没有改用 Joseph 形式，也没有在状态注入后另做完整流形误差坐标重置的协方差变换。

`updateByPoints()` 按观测维数选择三条数值路径：$M=1$ 用标量除法，$1<M\le24$ 求小观测矩阵逆，$M>24$ 用信息形式。标量分支还在创新方差中额外加入 $10^{-6}$。这些路径都在计算同类的状态修正。

## 12 两阶段更新怎样处理一整帧

### 12.1 第一阶段按时间桶推进

`KILO::process()` 将降采样点按 `curvature` 排序。对每个时间桶 $\widehat t_i$：

1. 消费包中时间严格早于 $\widehat t_i$ 的 IMU；每条先预测到 IMU 时间，再作 IMU 观测更新。
2. `predictUpdatePoint()` 将状态预测到桶时间。
3. 用预测位姿将桶内点变到世界系，并查询已有地图。
4. 组装该桶的 $z,H,V$，有匹配才进行一次非迭代激光更新。
5. 有更新时，用更新后的位姿重算该桶所有点的世界坐标及协方差；没有更新则保留预测结果。

第 $i$ 个点最终在第一阶段保存的世界坐标可写成：

$$
y_i^{(1)}=R_i^{(1)}(R_es_i+t_e)+p_i^{(1)}
$$

这里的 $R_i^{(1)},p_i^{(1)}$ 是该点所在桶处理完成时的状态，不同桶通常不同。这样可以把扫描过程中不同采样时刻的点展开到共同世界系，从而补偿运动畸变。第一阶段早期桶的结果不会因后续桶更新而自动重新估计。

第一阶段没有在每个点之前向地图插入本帧点；地图直到整帧更新完成后才更新。因此本帧激光匹配用的是先前帧建立的地图。

### 12.2 反投影统一到一个参考机体系

设第一阶段末尾状态为 $R_r,p_r$，`backpropagate()` 计算：

$$
\widetilde b_i=R_r^T(y_i^{(1)}-p_r)
$$

它把每个世界点表达在同一个参考机体系下。展开第一阶段世界点：

$$
\widetilde b_i=
R_r^TR_i^{(1)}(R_es_i+t_e)+R_r^T(p_i^{(1)}-p_r)
$$

右侧第一项补偿点采样时刻相对参考时刻的旋转，第二项补偿平移。$\widetilde b_i$ 是统一参考时刻的点，不再是原始采样瞬间的 $R_es_i+t_e$。

代码随后根据 $\widetilde b_i$ 重新调用测量噪声模型，生成第二阶段 `cloud_body` 的协方差；没有把第一阶段世界点协方差完整反变换回来。这是实现采用的近似。

### 12.3 第二阶段的固定先验

进入 `predictUpdateCloud()` 后保存 $x_0=\texttt{state\_before\_iter}$，作为本阶段固定先验。每次迭代 $j$ 用当前状态变换固定的去畸变点：

$$
y_i^{(j)}=R^{(j)}\widetilde b_i+p^{(j)}
$$

之后重新查询地图，构建平面/NDT 残差及鲁棒权重，再形成新的 $z_j,H_j,V_j$。对应关系会变化，因此整帧要反复线性化。

### 12.4 迭代增量中的先验项

当前迭代点和固定先验之间的误差记为：

$$
d_j=x_0\boxminus x_j
$$

其中旋转块是 $\operatorname{Log}((R^{(j)})^TR_0)$，其他块是先验值减当前值。用当前切空间近似，先验目标变为希望 $\delta x$ 接近 $d_j$：

$$
J_j(\delta x)=
\frac12(\delta x-d_j)^TP^{-1}(\delta x-d_j)+
\frac12(z_j-\overline H_j\delta x)^TV_j^{-1}
(z_j-\overline H_j\delta x)
$$

求导得：

$$
\delta x_j=K_jz_j+(I_{24}-K_j\overline H_j)d_j
$$

因为观测只用前六列，代码写成：

$$
\delta x_j=K_jz_j+d_j-K_jH_jd_j[0{:}6]
$$

第一次迭代时 $x_j=x_0$，有 $d_0=0$，所以只计算 $K_0z_0$。后续加入先验差，防止把同一个固定先验简单当成每轮都新获得的一次独立测量。

这是与当前实现一致的局部切空间近似。代码未额外引入将先验协方差在 SO(3) 切空间之间搬运的右雅可比矩阵。

### 12.5 迭代何时停止

代码同时检查：

$$
57.3\|\delta\theta_j\|<0.1,\qquad
100\|\delta p_j\|<0.1
$$

即旋转修正小于约 0.1°，位置修正小于 0.001 m。否则达到 `ieskf_max_iterations` 后停止。无有效约束时跳过本轮滤波更新。

中间迭代保持同一份先验 $P$，只在收敛或最后一次执行更新时收缩协方差。若最后一轮没有有效约束，就不会进入该轮的协方差更新。

第二阶段使用的点来自第一阶段，并且先验已经融合过第一阶段激光，二者存在相关性；当前两阶段算法没有显式维护这部分相关性，不能把两阶段理解成两次统计上完全独立的扫描测量。

### 12.6 输出点云与地图更新

迭代结束，用最终 $R_k,p_k$ 刷新全部世界点：

$$
y_i^{\mathrm{final}}=R_k\widetilde b_i+p_k
$$

之后 `insertPoints()` 将这些点写入地图，更新平面和子体素统计。输出点云的坐标关系为：

$$
b_i^{\mathrm{out}}=R_k^T(y_i^{\mathrm{final}}-p_k),\qquad
s_i^{\mathrm{out}}=R_e^T(b_i^{\mathrm{out}}-t_e)
$$

它们分别对应 `cloud_body` 和 `cloud_lidar`；`cloud_world` 对应 $y_i^{\mathrm{final}}$。第二阶段关闭时，世界点沿用各桶的第一阶段结果，再按最终参考位姿转换输出。

## 13 最终怎样得到每帧位移

### 13.1 每帧估计的首先是一个位姿

完成第 $k$ 帧后，从滤波器读取：

$$
T_k=T_{WI,k}=
\begin{bmatrix}R_k&p_k\\0&1\end{bmatrix}
$$

$p_k$ 是当前 IMU 原点在世界系的位置，是位置坐标。只有与另一帧比较，才得到帧间位移。

### 13.2 世界系的 IMU 位移向量

相邻两个有效输出帧之间：

$$
\Delta p_{I,k}^W=p_k-p_{k-1}
$$

其三个分量分别表示沿世界 $x,y,z$ 方向移动多少米。若中间有无效包，比较的是相邻有效帧，可能跨越不止一个雷达采样周期。

### 13.3 上一帧机体系中的相对位姿

将当前位姿变到上一帧的坐标系：

$$
\Delta T_{I,k}=T_{k-1}^{-1}T_k
=\begin{bmatrix}
R_{k-1}^TR_k&R_{k-1}^T(p_k-p_{k-1})\\0&1
\end{bmatrix}
$$

因此：

$$
\Delta R_{I,k}=R_{k-1}^TR_k,\qquad
\Delta p_{I,k}^{I_{k-1}}=R_{k-1}^T(p_k-p_{k-1})
$$

这是当前 IMU 原点在上一帧 IMU 系中的位置和朝向，也将当前 IMU 系点坐标变换到上一帧 IMU 系。世界系位移和机体系位移描述同一段运动，只是分量的参考轴不同。

### 13.4 位移长度与转角

面板显示的逐帧平移长度为：

$$
d_k=\|p_k-p_{k-1}\|
=\sqrt{(\Delta x)^2+(\Delta y)^2+(\Delta z)^2}
$$

旋转矩阵保持向量长度，所以在上一帧机体系计算范数会得到同样的 $d_k$。面板和 CSV 的 `frame_delta_translation` 正是这个 IMU 原点位移长度。

帧间旋转角可以由：

$$
\theta_k=\arccos\left(
\operatorname{clamp}\left(\frac{\operatorname{tr}(\Delta R_{I,k})-1}{2},-1,1\right)
\right)
$$

得到弧度，再乘 $180/\pi$ 变成角度。代码使用相对旋转的 `AngleAxis` 求同类转角，不是把欧拉角三分量直接相减。

### 13.5 雷达原点的位移

如果用户需要的是物理雷达原点，而不是 IMU 原点，先由固定外参算雷达位姿：

$$
R_{L,k}=R_kR_e,\qquad
p_{L,k}=p_k+R_kt_e
$$

这正是 `KILO::getRotLidar()`、`getPosLidar()` 的公式。两帧雷达原点的世界系位移为：

$$
\Delta p_{L,k}^W
=p_{L,k}-p_{L,k-1}
=(p_k-p_{k-1})+(R_k-R_{k-1})t_e
$$

第二项是杆臂旋转带来的平移。即使 IMU 原点不移动，只要机体转动且两个传感器原点不重合，雷达原点也会移动。

若要上一帧雷达系中的相对运动，则计算：

$$
\Delta T_{L,k}=T_{WL,k-1}^{-1}T_{WL,k}
=T_{IL}^{-1}\Delta T_{I,k}T_{IL}
$$

其平移块等于 $(R_{k-1}R_e)^T\Delta p_{L,k}^W$。固定外参的平移在这里不能随意约掉。

### 13.6 一次修正量与整帧位移的区别

一次激光更新得到的 $\delta p$ 表示“把当前预测位置校正多少”。整帧位移 $p_k-p_{k-1}$ 还包含本帧内多次运动预测，以及 IMU、第一阶段多个桶和第二阶段迭代带来的全部位置修正。

若将所有子步骤的位置变化展开，可以写成：

$$
p_k-p_{k-1}=
\sum_{\text{本帧预测步 }j}v_j\Delta t_j+
\sum_{\text{本帧更新步 }\ell}\delta p_\ell
$$

这是当前位置加法更新的账目展开，速度取每次预测当时的值。实际使用时直接对最终位置作差更清楚，也不易漏掉某个更新步骤。

### 13.7 累计路程与起终点距离

若要累计经过的路程，可按逐帧折线近似：

$$
S_N=\sum_{k=1}^{N}\|p_k-p_{k-1}\|
$$

若只问相对起点移动了多远，则为 $\|p_N-p_0\|$。往返运动会增加累计路程，却可能回到很小的起终点距离。需要雷达路程时，对 $p_{L,k}$ 使用同样的定义。

## 14 一个从激光误差到帧间位移的数值例子

需要两个倾斜平面、三个坐标均非零的雷达点、三轴旋转与平移联合更新的完整计算时，见 [三个三维雷达点匹配倾斜平面的完整数值例子](THREE_POINT_INCLINED_PLANES_EXAMPLE_CN.md)。该例包含真实的 5×6 数值矩阵、完整 24 维协方差传播、NDT 非对角协方差、两阶段更新及雷达外参杆臂；下文保留单方向的入门算例。

为突出计算关系，设只估计世界 $x$ 方向平移，其他分量固定，只有一个平面约束；忽略鲁棒降权即取权重为 1。这是标量示例，并非一帧真实数据的运行结果。

上一帧位置为 1.000 m。经过本帧运动预测，得到 $p^-=1.100$ m。当前点相对目标平面的几何距离为 $e=-0.060$ m，位置先验方差 $P=0.01$ m²，几何观测方差 $v=0.04$ m²。

第一步白化，得到：

$$
z=-\frac{-0.060}{\sqrt{0.04}}=0.300,\qquad
H=\frac{1}{\sqrt{0.04}}=5\ \mathrm{m}^{-1},\qquad V=1
$$

第二步计算增益和位置修正：

$$
K=\frac{PH}{H^2P+V}
=\frac{0.01\times5}{25\times0.01+1}=0.04\ \mathrm m
$$

$$
\delta p=Kz=0.04\times0.3=0.012\ \mathrm m
$$

第三步更新当前帧位置，再与上一帧作差：

$$
p^+=1.100+0.012=1.112\ \mathrm m,\qquad
\Delta p=1.112-1.000=0.112\ \mathrm m
$$

因此，激光误差是 0.060 m，一次滤波校正是 0.012 m，这一帧的最终位移是 0.112 m。三者对应不同的量。完整系统将这个标量过程扩展为多点、多方向、24 维状态及多次时序更新。

两个平面点和一个 NDT 点的完整数值计算见 [frame_update_numeric.py](examples/frame_update_numeric.py)。该脚本输出 5 行观测矩阵、白化创新、鲁棒观测方差、增益、第一阶段修正、第二阶段迭代和最终帧间位移。地图匹配特征与激光更新前的协方差是教学用输入；脚本不模拟原始 IMU 更新或体素搜索。

在工作空间根目录运行：

```bash
python3 src/kilo-map/doc/examples/frame_update_numeric.py
```

## 15 前端结果如何发布和交给后端

### 15.1 在线输出

[RosInterface::run](../legkilo/src/interface/ros2/ros_interface.cc#L522) 在 `process_result.valid` 为真时，将 $T_{WI,k}$ 和机体系点云交给后端：

```cpp
backend_->addFrame(
    process_result.cloud_body,
    makeIsometry3d(kilo_->getRotImu(), kilo_->getPosImu()),
    end_time, process_result.match_types, height);
```

随后 `publishOdomTFPath()` 用同样的 $R_k,p_k$ 组装 `/Odometry`、`camera_init -> base` 的 TF 和 `/path`。因此这些在线位姿的原点是 IMU 原点；函数名中含 `Lidar` 的位姿 getter 当前没有用于这里的 ROS 发布。

`ProcessResult::valid` 主要表示数据通过处理入口并完成本次流程；没有任何激光匹配时，后续帧仍可能为 `valid=true`，位置沿用预测和已执行的 IMU 更新。它不表示配准精度通过了质量检查。

### 15.2 关键帧与子地图

后端 [Backend::isKeyFrame](../legkilo/src/core/slam/backend/backend.cc#L208) 相对上一关键帧计算：

$$
\Delta T_{\mathrm{kf}}=T_{\mathrm{last\ kf}}^{-1}T_k
$$

平移长度或转角超过相应阈值就选为关键帧。默认配置阈值为 0.3 m、10°。关键帧影响后端点云累积和子地图划分，前端仍会估计并记录普通雷达帧。

设一张子地图首帧的前端世界位姿为 $F_s$，当前帧的前端位姿为 $F_k$。子地图内相对位姿为：

$$
A_k=F_s^{-1}F_k
$$

[Submap::addFrame](../legkilo/src/core/slam/backend/submap.cc#L20) 用 $A_k$ 把关键帧 `cloud_body` 变到子地图坐标系，累积为子地图点云。

### 15.3 后端优化的约束

因子图节点是子地图位姿 $B_s$。里程计边使用前端子地图原点的相对关系 $Z_{ab}=F_a^{-1}F_b$；回环检测对候选子地图进行几何配准验证后，提供另外的相对位姿约束。当前回环验证使用 GICP，可选 KISS-Matcher 初值。

设节点位姿为 $(R_a,p_a)$、$(R_b,p_b)$，测量为 $(R_m,t_m)$。平移预测和误差为：

$$
\widehat t_{ab}=R_a^T(p_b-p_a),\qquad
e_t=\widehat t_{ab}-t_m
$$

使用单位四元数表示旋转时，代码的旋转误差为：

$$
\widehat q_{ab}=q_a^{-1}q_b,\qquad
e_R=2\operatorname{vec}(q_m\widehat q_{ab}^{-1})
$$

$\operatorname{vec}$ 取四元数的三维虚部；在误差较小时，它近似旋转误差向量。最终因子为：

$$
r_{ab}=\Omega_{ab}^{1/2}
\begin{bmatrix}e_t\\e_R\end{bmatrix}
$$

平方根信息矩阵用平移、转角标准差的倒数设置权重。因子图最小化各边的加权误差平方和，回环边使用鲁棒核，并固定首个节点的位姿消除全局坐标自由度。

实现见 [RelativePoseFactor](../legkilo/src/core/slam/backend/factor_graph/ceres_factor.h) 和 [FactorGraph](../legkilo/src/core/slam/backend/factor_graph/factor_graph.cc)。这里求解的变量与前端 24 维 ESKF 状态不同，后端不会将优化结果回写前端 ESKF。

### 15.4 后端怎样恢复每一帧的轨迹

后端完成子地图优化后，把该子地图内每一帧保持的相对关系 $A_k$ 重新放到优化后的子地图原点 $B_s$：

$$
B_k=B_sA_k=B_sF_s^{-1}F_k
$$

这就是 [SLAMResultSaver::buildBackendTrajectory](../legkilo/src/core/slam/tool/slam_result_saver.cc#L708) 的逐帧恢复公式。普通雷达帧也能获得后端修正位姿，即使它们没有各自作为图节点优化。

需要后端逐帧位移时，应对这份恢复出的 $B_k$ 的位置作相邻差分；需要雷达原点位移时，再乘 $T_{IL}$。

同一子地图内的各帧共享一个刚体修正，帧间相对位姿保持不变。跨子地图边界则可能因两侧子地图修正不同而改变帧间相对关系。这也解释了为什么地图经回环调整后，历史轨迹会移动，而前端面板的历史位姿仍是原来的在线估计。

## 16 其他传感器模式的附加公式

### 16.1 LO 纯雷达模式

LO 没有 IMU。用最近两次激光校正位姿差分生成匀速预测输入：

$$
v_{\mathrm{cv}}=\frac{p_c-p_{\mathrm{prev}}}{t_c-t_{\mathrm{prev}}},\qquad
\omega_{\mathrm{cv}}=
\frac{\operatorname{Log}(R_{\mathrm{prev}}^TR_c)}{t_c-t_{\mathrm{prev}}}
$$

随后按：

$$
p^-=p+v_{\mathrm{cv}}\Delta t,\qquad
R^-=R\operatorname{Exp}(\omega_{\mathrm{cv}}\Delta t)
$$

外推到每个桶。这里 $v_{\mathrm{cv}},\omega_{\mathrm{cv}}$ 是外部缓存的预测输入；不能把 LO 位置外推误写成一定来自 `state_.vel_`。对应 `resetLoPredictInput()`、`updateLoPredictInput()` 和 `getFunctionfConstantVelocity()`。之后匹配、两阶段激光更新及位移差分仍沿用前述流程。

### 16.2 KILO 足式运动学数据

KILO 订阅 `HighState`，由 [Kinematics::processing](../legkilo/src/preprocess/kinematics.cc) 组装 `KinImuMeas`。IMU 读数来自 `HighState` 内部；此模式不同时创建独立 `imu_topic` 订阅。

设一条腿三个关节角为 $q_1,q_2,q_3$，大腿、小腿长度为 $l_t,l_c$，横向偏置为 $d$，髋位置偏置为 $o_x,o_y$。代码用 $f\in\{-1,1\}$ 区分前后腿，$l\in\{-1,1\}$ 区分左右腿。足端机体系位置为：

$$
\begin{aligned}
x_f&=-l_t\sin q_2-l_c\sin(q_2+q_3)+fo_x,\\
y_f&=ld\cos q_1+l_c\sin q_1\cos(q_2+q_3)
+l_t\cos q_2\sin q_1+lo_y,\\
z_f&=ld\sin q_1-l_c\cos q_1\cos(q_2+q_3)
-l_t\cos q_1\cos q_2.
\end{aligned}
$$

对关节角求导得到腿部雅可比 $J_f=\partial p_f/\partial(q_1,q_2,q_3)$，足端相对机体的速度是：

$$
\dot p_f=J_f\dot q
$$

接触状态根据足端力做滞回判断：腾空时超过上阈值才变为着地，着地时低于下阈值才变为腾空。只对接触足追加约束，避免把摆动腿当成世界系静止点。

若接触足无滑动，其世界位置 $y_f=Rp_f+p$ 的导数应接近零：

$$
0\approx\dot y_f=v+R(\omega\times p_f+\dot p_f)
$$

定义 $u_f=\omega\times p_f+\dot p_f$，对应创新与雅可比非零块为：

$$
z_f=-v-Ru_f,\qquad
H_{f,\theta}=-R[u_f]_\times,\quad
H_{f,v}=I_3,\quad
H_{f,\omega}=-R[p_f]_\times
$$

这些是预测模型 $v+Ru_f$ 的导数；特别是速度块为正单位阵，与实际赋值一致。`KILO.cc` 中部分旧注释写成 $-I_3$，不能据此改变公式的符号。

若接触足数为 $N_c$，就把 6 行 IMU 和 $3N_c$ 行足端约束堆成 $(6+3N_c)\times24$ 的 `ki_h`，调用 `updateByKinImu()`。它补充速度约束，再由状态传播和激光共同确定位置。

### 16.3 可选气压高度

气压高度当前不进入前端 IESKF，而是在后端给子地图加高度因子。同步时选扫描结束前且未过期的样本，后端为每张刚性子地图最多使用一个代表观测。

设子地图中的高度传感器位置为 $s_h$，子地图世界位姿为 $(R_s,p_s)$，慢变气压偏置为 $b_s$，完成首个样本基准对齐的高度为 $h$。高度残差是：

$$
r_h=\frac{e_z^T(R_ss_h+p_s)+b_s-h}{\sigma_h}
$$

其中 $e_z=(0,0,1)^T$。分子比较传感器预测世界高度与测得高度；$s_h$ 已包含帧到子地图的相对变换和 IMU 到高度传感器的杆臂。

相邻有高度观测的节点间，偏置随机游走约束为：

$$
r_b=\frac{b_s-b_{\mathrm{prev}}}{q_b\sqrt{\Delta t}}
$$

$q_b$ 是随机游走密度；允许气压偏置缓慢变化。高度测量标准差还按样本时效膨胀：

$$
\sigma_h=\sqrt{\sigma_0^2+(v_{z,\max}\,\mathrm{age})^2}
$$

旧样本可能对应不同的竖直位置，因此年龄越大，权重越低。实现见 [barometer_factor.h](../legkilo/src/core/slam/backend/factor_graph/barometer_factor.h) 与 `FactorGraph::addBarometerHeight()`。高度修正最终通过 $B_k=B_sF_s^{-1}F_k$ 影响后端逐帧轨迹。

## 17 阅读代码与检查结果的顺序

### 17.1 关键位置速查

以下行号按当前工作区整理，后续源码编辑可能使其移动，函数名可用于稳定搜索。

| 要回答的问题 | 文件与函数 | 当前行号 |
| --- | --- | --- |
| 默认读取哪个配置 | `launch_ros2/mid360.py` | 约 10 |
| 点时间如何生成 | `preprocess/lidar_processing.cc`，`hesaiHandler` | 160 |
| 一帧数据在哪里同步 | `interface/ros2/ros_interface.cc`，`syncPackage` | 403 |
| 前端从哪里被调用 | 同上，`run` | 522 |
| 一帧计算的总流程 | `core/slam/frontend/KILO.cc`，`process` | 1003 |
| 首帧如何建图 | 同上，`initializeMap` | 388 |
| 点协方差如何传播 | 同上，`computeWorldPointCov` | 428 |
| 如何对齐点云参考时刻 | 同上，`backpropagate` | 451 |
| 用什么时间步预测 | 同上，`eskfPredict` | 523 |
| 第一阶段在哪里组矩阵 | 同上，`predictUpdatePoint` | 565 |
| 第二阶段在哪里组矩阵 | 同上，`predictUpdateCloud` | 724 |
| IMU 创新在哪里组装 | 同上，`predictUpdateImu` | 885 |
| 足端观测在哪里组装 | 同上，`predictUpdateKinImu` | 929 |
| 惯性状态如何推进 | `core/slam/frontend/eskf.cc`，`getFunctionfInertial` | 37 |
| 状态转移矩阵是什么 | 同上，`getFxInertial` | 84 |
| 一次激光更新怎样求解 | 同上，`updateByPoints` | 178 |
| 整帧迭代怎样求解 | 同上，`updateByCloud` | 235 |
| 修正怎样写回位置和旋转 | `core/slam/frontend/State.cc`，`operator+=` | 32 |
| 平面匹配与白化 | `core/slam/frontend/gaussian_voxel_map.cc`，`buildPoint2PlaneResidual` | 317 |
| NDT 匹配与白化 | 同上，`buildNdtResidual` | 413 |
| 帧间位移长度在哪里输出 | `KILO.cc`，`emitFrameDiagnostic` lambda | 1032 |
| 后端逐帧位姿怎样恢复 | `core/slam/tool/slam_result_saver.cc`，`buildBackendTrajectory` | 708 |

### 17.2 观察哪些值

默认配置启用诊断 CSV，路径为 `legkilo/result/mid360_20261030/frontend_diagnostics.csv`。关键字段如下。

| 字段 | 对应量 | 使用方式 |
| --- | --- | --- |
| `pos_x,pos_y,pos_z` | $p_k$ | 对相邻有效帧作差得到世界系 IMU 位移向量 |
| `frame_delta_translation` | $\|p_k-p_{k-1}\|$ | 直接读取逐帧 IMU 平移长度 |
| `frame_delta_rotation_deg` | 相邻有效帧转角 | 检查转动变化 |
| `vel_x,vel_y,vel_z` | $v_k$ | 检查当前世界系速度估计 |
| `p2p_first,ndt_first` | 第一阶段匹配数量 | 看逐桶约束是否充足 |
| `p2p_second,ndt_second` | 第二阶段末次线性化匹配数量 | 看整帧最终采用的约束数量 |
| `imu_input_num,imu_remaining_num` | 包中 IMU 输入和剩余数量 | 检查实际消费进度 |
| `p2p_residual_p95,ndt_residual_p95` | 白化误差统计 | 衡量相对噪声尺度的误差，单位不是米 |
| `information_min_eigenvalue` | $H^TV^{-1}H$ 最小特征值 | 辅助检查激光约束的弱方向 |

信息矩阵最小特征值是混合旋转和平移参数尺度下的诊断值，不是位移误差或精度保证。第二阶段统计取最后一次线性化时的结果，不能当成最终位姿重新匹配后的误差。

若要雷达原点的位移向量，可读取每帧完整姿态和位置，计算 $p_{L,k}=p_k+R_kt_e$ 再相减。只有 `frame_delta_translation` 这个长度标量，无法恢复三维位移方向及杆臂引起的变化。

### 17.3 排查位移异常时优先核对

1. 点时间是否被正确转换为秒，绝对时间是否被重复加消息头时间。
2. IMU 时间修正的符号与大小，扫描末尾与实际状态参考时刻是否一致。
3. 外参是否按 LiDAR 到 IMU 使用；已有 README 的方向描述应与实际变换式核对。
4. 首帧是否静止，重力方向、加速度尺度及初始陀螺偏置是否合理。
5. 是否有足够匹配；有 `valid` 输出但无激光约束时是否主要靠预测在前进。
6. 对比的是前端在线轨迹、后端修正轨迹、IMU 原点还是雷达原点。

## 18 一帧计算的伪代码

```text
接收点云：
    解析 xyz 和逐点时间，过滤无效点
    计算原始扫描 begin_time 和 end_time
    curvature = 量化后的相对秒偏移
    lidar_cache.push(LidarScan)

接收 IMU：
    corrected_stamp = raw_stamp + imu_time_offset
    imu_cache.push(IMU)

主循环：
    等待 IMU 最新时间覆盖扫描末尾
    syncPackage -> MeasGroup
    降采样并保留被选中点的时间

    若是首帧：
        IMU 均值 -> 初始重力、旋转和陀螺偏置
        建立第一份高斯体素地图
        设预测与更新时间为原始 end_time
    否则：
        按 curvature 排序并分桶
        对每个桶：
            对包中早于桶时间的 IMU：
                先传播 P，再传播 x
                组装 IMU 创新并更新 x、P
            传播到桶时间
            将桶内雷达点变到机体和世界
            在已有地图上优先找平面，失败再找 NDT
            白化 + Cauchy 权重 -> 堆叠 z、H、V
            有匹配则求 delta_x 并更新 x、P
            保存该桶的世界点

        若开启第二阶段：
            用当前 R、p 将世界点反投影到统一参考机体系
            保存当前状态作为固定迭代先验
            重复直到收敛或迭代次数达到上限：
                用当前状态变换整帧参考点
                重新匹配并组装 z、H、V
                求 delta_x = K*z + d_prior - K*H*d_prior_pose
                更新名义状态
                收敛或最后一轮才更新协方差
            用最终位姿刷新世界点

        将本帧世界点插入高斯体素地图

    读取 R_k、p_k
    与上一有效帧比较 -> 世界系位移、位移长度和相对转角
    cloud_world / cloud_body / cloud_lidar -> ProcessResult
    机体系点云 + T_WI -> Backend.addFrame
    T_WI -> Odometry / TF / Path

    若需要雷达原点位移：
        p_Lk = p_k + R_k * extrinsic_T
        delta_p_L = p_Lk - p_Lprev

后端异步处理：
    关键帧累积为子地图
    里程计边 + 回环边 + 可选高度因子 -> 优化子地图原点
    B_k = B_submap * inverse(F_submap) * F_k
    对恢复出的逐帧 B_k 计算后端位移
```
