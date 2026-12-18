# kilo-map 地图管理方法、技术框架与执行流程

本文说明 kilo-map 当前代码中的地图如何构建、维护和导出。这里的“地图”分为三层：用于实时匹配的前端高斯体素地图、用于后端优化的局部子地图，以及按需生成的全局点云地图。三者用途和保存方式不同。

运行示例以 ROS 2 和 MID360 配置为主；ROS 1 使用另一套通信入口，复用相同的前端、后端和导出逻辑。

| 地图层次 | 管理对象 | 存储形式 | 更新频率 | 用途 |
| --- | --- | --- | --- | --- |
| 前端匹配地图 | `GaussianVoxelMap` | 内存中的平面和高斯统计，位于世界坐标系 | 每个有效输入帧增量更新 | 实时匹配与位姿估计 |
| 后端局部子地图 | `Submap`、`Backend` | 局部坐标 PCD，加原始和优化后位姿 | 关键帧累积，完成时写盘，优化时更新位姿 | 保存几何、回环验证、全局一致性 |
| 导出全局地图 | `SLAMResultSaver`、`TiledMap` | 已按后端位姿变换的全局点云文件 | 用户保存时生成 | 完整点云、空间分块或逐子地图交付 |

阅读顺序：第 1–4 节介绍地图管理机制、导出格式和参数，第 5 节说明技术框架，第 6 节串联源码执行顺序，第 7 节给出运行操作，第 8–10 节说明显示、实现边界和源码入口。

```mermaid
flowchart LR
    A[激光雷达帧] --> A1[距离过滤与体素降采样]
    A1 --> B[两阶段 ESKF 与高斯体素地图]
    B -->|机体坐标系点云和 IMU 位姿| C[后端关键帧筛选]
    C --> D[局部子地图 PCD]
    D --> E[因子图和回环优化]
    E --> F[优化后的子地图位姿]
    D --> G[Save Result 导出]
    F --> G
    G --> H[单幅、分块或逐子地图的全局地图]
```

## 处理方法速查

| 处理环节 | 实际方法 | 主要代码 |
| --- | --- | --- |
| 输入清理 | 按距离裁剪、隔点采样、排除 NaN；Livox CustomMsg 分支还筛选 tag | `preprocess/lidar_processing.cc` |
| 空间降采样 | 每体素取一个组内代表点，或按体素配额保留多个点 | `common/voxel_grid.hpp` |
| 运动补偿 | 按点时间分桶进行 ESKF 更新，可再进行整帧 IESKF 精化 | `frontend/KILO.cc` |
| 实时匹配和建图 | 点到平面优先、失败时回退 NDT；增量高斯统计、哈希索引和 LRU 淘汰 | `frontend/gaussian_voxel_map.*` |
| 子地图管理 | 按关键帧累积局部点云，按帧数、首末距离或空闲条件切图，压缩 PCD 写盘 | `backend/backend.cc`、`backend/submap.cc` |
| 全局优化 | KD-Tree 找回环候选，GICP 验证，可用 KISS-Matcher 提供初值；Ceres 优化子地图位姿 | `backend/loop_closure/`、`backend/factor_graph/` |
| 高度约束，可选 | 气压高度因子与偏置随机游走因子共同约束高程 | `backend/factor_graph/barometer_factor.h` |
| 地图交付 | 按优化位姿变换局部 PCD，导出 Single、Tiled 或 Submap；Single、Tiled 可再次降采样 | `tool/slam_result_saver.cc`、`tool/tiled_map.cc` |

表中的 `frontend/`、`backend/`、`tool/` 均位于 `legkilo/src/core/slam/`；具体文件链接见第 10 节。

## 1. 前端：用于实时匹配的高斯体素地图

前端将经过降采样的激光点转换到世界坐标系，并计算点的不确定度。初始化和每帧状态更新后，点被增量插入 `GaussianVoxelMap`。每个父体素可维护平面特征，以及供 NDT 残差使用的子体素均值、协方差和观测噪声；匹配时在当前体素或邻域体素中寻找约束。相关实现见 [`KILO.cc`](../legkilo/src/core/slam/frontend/KILO.cc) 和 [`gaussian_voxel_map.cc`](../legkilo/src/core/slam/frontend/gaussian_voxel_map.cc)。

该地图常驻内存，使用 `capacity` 限制父体素数。插入点时，新建或重新访问的体素被移到 LRU 队列前端；超过容量时移除最久未在**插入流程**中访问的体素。它服务于实时里程计，不是 `Save Result` 输出的全局 PCD；后端回环优化也不会回头重排其中的体素。

### 1.1 输入点云处理

[`LidarProcessing`](../legkilo/src/preprocess/lidar_processing.cc) 将不同消息格式统一为带相对时间的点云。通用处理包括 `min_range` / `max_range` 距离裁剪、`filter_num` 隔点采样和 NaN 检查。Livox CustomMsg 分支从第 1 号点开始处理，并保留 `(tag & 0x30)` 为 `0x00` 或 `0x10` 的点；该规则不用于所有 PointCloud2 分支。

有逐点时间的分支通过 `time_scale` 换算成秒，将相对扫描起始时间按 2 ms 量化后写入 `curvature` 字段，供运动补偿使用。KITTI 分支没有逐点时间，`curvature` 为零，并带有专用的 0.205° 扫描校正。

之后由自研 [`VoxelGrid`](../legkilo/src/common/voxel_grid.hpp) 降采样。进入采样流程时，两种模式都通过体素键计算、排序和分组组织输入点，选择规则如下：

| `voxel_grid_mode` | 模式 | 当前实现 |
| --- | --- | --- |
| `0` | `MedianRepresentative` | 每组取排序结果中间位置对应的一个原始点；组内没有按坐标或到中心的距离再次排序 |
| `1` | `RandomPerVoxelQuota` | 按占用体素数分配每体素点数配额，组内按等间隔索引取点；总候选过多时使用 `std::sample` 裁剪 |

`MedianRepresentative` 保留输入点本身，不计算质心、坐标中位数或最近体素中心点。`RandomPerVoxelQuota` 中 `voxel_grid_target_num` 用于计算配额；输出不保证恰好等于目标点数。当输入点数不超过目标时直接复制；其余情况下的裁剪上限为 `ceil(voxel_grid_overshoot × voxel_grid_target_num)`。当前 MID360 参数为 `3000 × 1.5`，所以输出上限为 **4500 点**，也可能少于 3000 点。

### 1.2 存储结构

父体素的三维整数索引编码为 `VoxelKey`。地图通过 `unordered_map<VoxelKey, list 迭代器>` 按空间键定位体素，使用 `list<pair<VoxelKey, VoxelPtr>>` 管理 LRU 顺序。它不是以机器人位置为中心裁剪固定尺寸立方体的滑窗。

每个父体素包含两类几何表示：

- **Plane：**增量累积点和协方差统计，通过特征分解拟合平面，保存中心、法向及不确定度。点数满足条件才建立平面；累计点数超过 `voxel_max_num` 后冻结平面统计，释放相关累加器。
- **SubGrid：**NDT 开启时懒创建。实际代码 `kDim = 2`，因此有 **2 × 2 × 2 = 8 个子体素**；部分旧注释中的“3 × 3 × 3”不是实际维度。每个子体素维护点数、均值、协方差和测量噪声累计值。

地图保存的是统计量，并非全部历史原始点。`voxel_max_num` 控制平面统计冻结，不能理解为对整个父体素或 NDT 历史观测的统一硬截断。

### 1.3 插入和查找

`GaussianVoxelMap::insertPoints()` 的顺序是：

1. TBB 并行计算每个世界系点的体素键。
2. `tbb::parallel_sort` 按键排序，将同一父体素的点排在一起。
3. 串行遍历分组，找到或新建体素，更新 LRU 顺序。
4. 按开关更新 Plane、SubGrid，并在满足条件时拟合平面。
5. 新建体素导致数量超过 `capacity` 时，删除链表尾体素。

残差查询本身不刷新 LRU。`nearby_type = 0 / 1 / 2` 分别查询当前体素、当前加六邻域、当前加 26 邻域，共 1 / 7 / 27 个父体素。

匹配时**优先使用点到平面约束**。NDT 开启时，未启用平面匹配或平面匹配失败的点才尝试 NDT。同一个点使用通过的那一类残差。代码中的 `P2P` 在此指 point-to-plane。

NDT 主匹配函数 `buildNdtResidual()` 遍历邻域父体素内**所有非空且点数达标的子体素**，以分布均值为候选中心。候选均值与查询点的距离不能超过父体素边长的一半；协方差正则化和 Cholesky 白化成功后，选择欧氏距离最小的候选。`SubGrid::nearest()` 虽然保留了按位置直接命中 cell 的接口，但当前 NDT 残差构造没有调用该接口。

### 1.4 运动补偿和异常匹配抑制

[`KILO::process()`](../legkilo/src/core/slam/frontend/KILO.cc) 先初始化参考地图，后续帧依次执行：

1. **第一阶段：**按逐点相对时间排序分桶，将状态预测到对应时刻，用该桶的点查询地图并执行 ESKF 更新，补偿一帧内部的运动畸变。
2. **第二阶段，可选：**`backpropagate()` 按第一阶段结束时的滤波位姿，将展开后的世界系点统一转到机体系；`predictUpdateCloud()` 再在整帧上迭代更新位姿，由 `enable_second_step_eskf` 和 `ieskf_max_iterations` 控制。
3. **地图更新：**将最终世界系高斯点插入地图；该更新不依赖后端关键帧选择。

点的测量协方差由测距和角度误差建模，再传播到机体系、世界系。点到平面匹配综合点与平面的不确定度，使用 3σ 门限排除偏差过大的候选，并在通过候选中选择高斯概率密度最高者。NDT 使用子体素分布协方差、子体素内观测的平均测量噪声和当前点测量噪声构造观测协方差。两类残差经过归一化后，再用 Cauchy 核降低大残差的权重。

## 2. 后端：局部子地图与位姿管理

前端把每帧的**机体（IMU）坐标系点云**、当前 IMU 位姿和时间戳送给后端。第一帧必定是关键帧；之后当相对上一个关键帧的平移或旋转超过 `kf_trans_threshold`、`kf_degree_threshold` 中任一阈值时，才把点云加入当前子地图。非关键帧仍会记录前端位姿。见 [`backend.cc`](../legkilo/src/core/slam/backend/backend.cc)。

子地图的第一帧位姿定义其局部原点。加入关键帧时，使用 `T_子图_帧 = T_世界_子图⁻¹ × T_世界_帧` 把点云变换到**子地图局部坐标系**后累积，因此运行时的 `submap_<id>.pcd` 不是全局坐标点云。子地图达到关键帧数量上限 `kf_max_num_submap`、首末关键帧距离上限 `kf_max_dist_submap`，或后端长时间未收到新帧时结束；停止 SLAM 时也会结束当前非空子地图。完成时以 0.1 m 的体素分辨率降采样，写入压缩二进制 PCD，然后释放内存中的点云；需要时可从 PCD 重新加载。见 [`submap.cc`](../legkilo/src/core/slam/backend/submap.cc)。

这里“第一帧”指实际加入子地图的第一张关键帧。关键帧判定的首帧标记属于整次运行，创建新子地图不会将其重置。数量、距离判断均使用 `>=`；距离是首末关键帧的欧氏距离，不是累计路程。`kf_max_num_submap` 是**单个子地图内的关键帧数上限**，不是总共最多保留多少张子地图。空闲收尾使用挂钟等待时间；内置 **Rosbag Playback** 暂停时，后端会跳过空闲收尾，停止请求仍会收尾。外部 `ros2 bag play` 的暂停状态没有通过该接口传入，停流仍可能触发空闲切图。

子地图中 `origin_` 保存固定的前端原点位姿，`origin_opti_` 保存可变的后端优化位姿。释放点云不会删除子地图 ID、位姿和帧位姿等元信息。

每个完成的子地图是因子图的一个节点。后端加入里程计约束、经过验证的回环约束并优化节点位姿。优化结果更新的是子地图的**位姿**；局部 PCD 本身不因回环而重写。运行期间的 `submaps.csv` 同时记录前端原点位姿和当前后端优化位姿，`loop_edges.csv` 记录回环边。后端每次更新都会刷新这些文件，前端逐帧记录则在停止时完整写入 `frontend_frames.csv`。见 [`slam_result_recorder.h`](../legkilo/src/core/slam/tool/slam_result_recorder.h)。

默认运行时目录是编译时 `ROOT_DIR/result/temp/`；配置 `temp_result_save_folder` 可改变最后一级目录名。后端初始化时会清空该运行时目录。目录包含：

| 文件 | 内容 |
| --- | --- |
| `submap_<id>.pcd` | 子地图局部坐标系点云 |
| `submaps.csv` | PCD 路径、前端原点位姿、后端优化位姿 |
| `frontend_frames.csv` | 每帧时间戳、所属子地图、关键帧标记、前端 IMU 位姿 |
| `loop_edges.csv` | 已记录的回环约束 |
| `config.yaml` | 本次运行的配置快照 |
| `factor_graph.g2o` | 每次图优化后写出的节点和边快照 |
| `frontend_diagnostics.csv` | 启用诊断 CSV 时产生的逐帧匹配和状态记录 |

`ROOT_DIR` 在 CMake 中定义为 `legkilo` 源码包目录。未配置目录名时使用 `/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/result/temp/`；当前 `mid360.py` 默认配置显式指定 `mid360_20261030`，因此使用同级的 `result/mid360_20261030/`。这些路径不随启动终端的当前目录改变。`frontend_frames.csv` 的完整帧记录在停止时写入，运行中只有表头不代表没有处理过帧。

ROS 2 下可运行 `ros2 launch legkilo backend_submaps.py` 查看已完成的后端子地图。对应节点监听运行时 `submaps.csv`，读取局部 PCD，按优化位姿变换到全局坐标后发布彩色点云；若使用了其他 `temp_result_save_folder`，需同步设置节点的 `result_dir` 参数。见 [`backend_submap_publisher_ros2.cc`](../legkilo/src/apps/backend_submap_publisher_ros2.cc)。

## 3. 导出：从子地图生成全局地图

在可视化界面的 **File → Save Result** 中确认后，程序请求停止 SLAM，再打开保存配置窗口。选择输出文件夹，勾选 **save global map enable**，设置坐标类型和地图模式，点击 **Save**。轨迹和 `save SLAM running result enable` 是独立选项。导出器从运行时的 `submaps.csv`、局部 PCD 和配置快照读取数据；输出目录会在写入前被清空，所以应选择专用目录。输出目录不能与运行时目录相同，也不能是其父目录。见 [`save_slam_result_modal.cc`](../legkilo/src/viewer/viewer_modal/save_slam_result_modal.cc) 和 [`slam_result_saver.cc`](../legkilo/src/core/slam/tool/slam_result_saver.cc)。

停止请求与保存窗口在不同线程处理；当前弹窗没有等待后端停止完成的屏障。实际点击保存前，应确认日志已出现 `Backend stopped`，以免读取尚未完整刷新的记录。

| 模式 | 输出 | 适用场景 |
| --- | --- | --- |
| **Single** | `global_map/global_map.pcd`、`summary.yaml` | 一次性读取完整点云；导出时会把全部子地图合并到内存 |
| **Tiled** | `map_tiles/clouds/tile_<ix>_<iy>.pcd`、`tile_index.csv`、`tile_scheme.yaml` | 按空间范围加载局部地图 |
| **Submap** | `submaps_global/clouds/submap_<id>.pcd`、`submap_index.csv` | 按子地图管理已变换到全局坐标的点云 |

三种模式都从局部 PCD 读取点云，并使用 `submaps.csv` 中的**后端优化位姿**导出。`Submap` 模式输出的 PCD 已在全局坐标系，不能再用其索引中的位姿重复变换。`Single` 和 `Tiled` 可选择额外的体素降采样；`Submap` 模式没有这一导出选项，但运行时子地图在完成时已经降采样。

`Single` 导出时持有完整合并点云，峰值还包含处理中的临时副本；`Submap` 逐张处理；`Tiled` 通过活跃块缓存控制合并过程的规模。导出器将可选降采样分辨率的下限限制为 0.05 m。

### 分块规则

`Tiled` 按全局点的 XY 坐标分块，Z 不参与分块。边长为 `s` 时，块键为 `ix = floor(x/s)`、`iy = floor(y/s)`，负坐标同样按向下取整处理。`tile_index.csv` 记录块编号、XY 边界、中心、点数及相对 PCD 路径；`tile_scheme.yaml` 记录块大小、坐标类型和降采样设置。导出器最多保留 20 个活跃块点云，淘汰时写盘并释放；再次写入同一块会重新加载。所有块写完后，若启用降采样，再逐块处理。界面允许 20–500 m 的块边长，并按 10 m 取整；导出器还会将块边长下限限制为 20 m。分块实现见 [`tiled_map.cc`](../legkilo/src/core/slam/tool/tiled_map.cc)。

例如边长 50 m 时，点 `(12, 73, 2)` 进入 `tile_0_1.pcd`，点 `(-1, 0, 2)` 进入 `tile_-1_0.pcd`。缓存限制不是整张地图最多 20 块，也不是内存字节上限；当前子地图点云及其分组临时点云仍需占用内存。LRU 编排实际位于 `SLAMResultSaver::saveTiledGlobalMap()`，`TiledMap` 封装块的查找、加载、写盘、释放与索引生成。

### 坐标类型

配置中的 `extrinsic_T`、`extrinsic_R` 表示激光雷达到 IMU 的变换 `T_I_L`。局部子地图的点来自 IMU 坐标系点云。导出器在 **IMU** 模式下使用后端子地图位姿 `T_W_S` 变换局部点；在 **LIDAR** 模式下，当前实现使用 `T_I_L⁻¹ × T_W_S` 变换局部点。轨迹导出的 LIDAR 位姿则使用 `T_W_I × T_I_L`。因此消费地图与轨迹时，应分别遵循导出文件中的 `coord_type` 和实际变换约定，避免再对 PCD 施加一次外参。

地图 LIDAR 模式对整个全局结果左乘外参逆变换；轨迹 LIDAR 模式在右侧乘外参，输出雷达在原世界系中的位姿。不能仅凭两者都标为 `lidar`，就假定全局参考系完全相同。需要直接叠加地图和轨迹时，可先将两者统一导出为 IMU 模式；使用 LIDAR 模式前应核对消费端坐标定义。

导出目录根部还会生成 `manifest.yaml` 和 `README.md`，并复制配置为 `configs/slam.yaml`（前提是运行时配置快照存在）。如果勾选 `save SLAM running result enable`，还会生成 `slam_runtime/`：包含**未变换的局部子地图 PCD**、优化位姿索引、回环边和因子图参数，供离线地图编辑使用。它与上述三种供直接使用的全局地图格式不同。

### 轨迹怎样生成

轨迹可选 `Frontend` / `Backend` / `All`，以及 TUM / KITTI 格式。前端轨迹来自逐帧原始 IMU 位姿；后端轨迹按所属子地图施加同一个刚体修正，不是独立优化每一帧。

约定 $T_{A B}$ 表示将 B 系坐标变换到 A 系，W 为世界系、I 为 IMU 系、S 为子地图局部系，则帧 k 的后端 IMU 位姿为：

$$
T_{W I}^{back}(k)=T_{W S}^{back}(T_{W S}^{front})^{-1}T_{W I}^{front}(k)
$$

TUM 每行包含时间戳、平移与四元数；KITTI 输出展开的 3 × 4 位姿矩阵，并额外生成时间戳文件。轨迹放在 `trajectories/`，例如 `frontend_imu_tum.txt`、`backend_imu_tum.txt`。

### 目录结构速查

下面列出所有可能产物；一次全局地图导出只选择三种模式之一，其余内容随勾选项生成。

```text
本次专用输出目录/
├── README.md
├── manifest.yaml
├── configs/slam.yaml
├── trajectories/
├── global_map/                      # Single
│   ├── global_map.pcd
│   └── summary.yaml
├── map_tiles/                       # Tiled
│   ├── clouds/tile_<ix>_<iy>.pcd
│   ├── tile_index.csv
│   └── tile_scheme.yaml
├── submaps_global/                  # Submap：点已在导出全局坐标中
│   ├── clouds/submap_<id>.pcd
│   └── submap_index.csv
└── slam_runtime/                    # 勾选运行结果保存时
    ├── submaps/submap_<id>.pcd      # 保留子地图局部坐标
    ├── submap_index.csv
    ├── loop_edges.csv
    ├── graph_summary.yaml
    └── README.md
```

### 本工作区已有地图

工作区根目录的 [`map/`](../../../map/README.md) 已有一份 Single 导出。其 [`manifest.yaml`](../../../map/manifest.yaml)、[`summary.yaml`](../../../map/global_map/summary.yaml) 和 PCD 文件头记录如下：

| 项目 | 已有导出值 |
| --- | --- |
| 点云文件 | `map/global_map/global_map.pcd` |
| 点数 | `537368` |
| 坐标类型 | `lidar`，按上面的地图导出变换约定解释 |
| 导出时额外降采样 | 关闭；记录中的 `voxel_resolution: 0.2` 未应用 |
| 轨迹和运行中间结果 | 均未导出 |

导出时未额外降采样，不代表点云未经前端采样和后端 0.1 m 子地图降采样。该目录提供最终合并点云；若需重新调整原子地图位姿，应另行保留运行时目录或导出 `slam_runtime/`。

## 4. 常用参数

以下参数在 [`legkilo/config/`](../legkilo/config/) 的各数据集 YAML 中设置。数值应以实际使用的配置为准。

| 参数 | 作用 |
| --- | --- |
| `min_range`、`max_range`、`filter_num` | 输入距离裁剪和隔点采样 |
| `voxel_grid_resolution`、`voxel_grid_mode` | 输入点云降采样尺度和模式 |
| `voxel_grid_target_num`、`voxel_grid_overshoot` | 配额采样目标和候选数量上限倍率 |
| `voxel_size`、`capacity` | 前端父体素边长、内存中父体素数量上限 |
| `p2plane_enable`、`ndt_enable` | 开启平面或 NDT 匹配约束 |
| `nearby_type` | 匹配搜索范围：`0` 当前体素，`1` 当前加六邻域，`2` 当前加 26 邻域 |
| `kf_trans_threshold`、`kf_degree_threshold` | 后端关键帧平移、旋转阈值 |
| `kf_max_num_submap`、`kf_max_dist_submap` | 子地图结束的关键帧数和首末关键帧距离阈值 |
| `submap_idle_finish_timeout` | 后端空闲结束子地图的等待时间，未配置时默认 1 s |
| `loop_closure_enable` | 是否运行回环检测与回环约束优化 |
| `barometer_enable` | 是否启用后端气压高度约束 |
| `temp_result_save_folder` | 运行时结果目录在 `result/` 下的名称，未配置时为 `temp` |

**选择建议：**需要整张点云文件时选 `Single`；需要按 XY 范围加载时选 `Tiled`；需要以子地图为单位查看或处理全局点云时选 `Submap`；需要保留可重新调整子地图位姿的原始材料时同时勾选 `save SLAM running result enable`。

### 当前 MID360 配置实例

以下数值来自当前 [`mid360.py`](../legkilo/launch_ros2/mid360.py) 默认选择的 [`mid360_20261030.yaml`](../legkilo/config/mid360_20261030.yaml)。launch 从安装目录读取配置；显式传入 `config_file` 时以传入文件为准。

| 参数 | 当前示例值 | 说明 |
| --- | --- | --- |
| `sensor_type` | `LIO` | 雷达与 IMU 融合 |
| `lidar_topic`、`imu_topic` | `/livox/lidar`、`/livox/imu` | 数据输入话题 |
| `lidar_type` | `3` | 适配本数据包的 PointCloud2 字段，复用 Hesai 解析分支；硬件仍为 MID360 |
| `time_scale`、`imu_time_offset` | `1e-9`、`0.0 s` | 逐点时间单位与 IMU 时间对齐 |
| `min_range`、`max_range`、`filter_num` | `0.7 m`、`150 m`、`1` | 距离裁剪，保留每个通过检查的输入点 |
| `voxel_grid_resolution` | `0.5 m` | 输入降采样尺度 |
| `voxel_grid_mode`、`voxel_grid_target_num` | `1`、`3000` | 配额采样模式和目标点数 |
| `voxel_grid_overshoot` | `1.5` | 配合目标 3000 点，输出上限为 4500 点 |
| `voxel_size`、`capacity` | `0.5 m`、`300000` | 前端父体素尺度与数量上限 |
| `p2plane_enable`、`ndt_enable` | 均为 `true` | 平面优先，失败时回退 NDT |
| `nearby_type`、`voxel_max_num` | `1`、`50` | 七体素邻域，平面统计冻结阈值 |
| `enable_second_step_eskf`、`ieskf_max_iterations` | `true`、`3` | 开启第二阶段，最多三次迭代 |
| `kf_trans_threshold`、`kf_degree_threshold` | `0.3 m`、`10°` | 相对上一关键帧的筛选阈值 |
| `kf_max_num_submap`、`kf_max_dist_submap` | `20`、`5 m` | 单子地图的帧数与首末距离阈值 |
| `submap_idle_finish_timeout` | 未配置，代码回退 `1 s` | 后端无新帧时收尾 |
| `loop_closure_enable` | `true` | 当前默认配置开启回环 |
| `loop_search_radius`、`loop_min_id_separation` | `10 m`、`5` | 候选空间半径与子地图 ID 间隔，非帧间隔 |
| `loop_icp_fitness_threshold` | `0.7` | 最小源点云内点比例 |
| `loop_kiss_matcher_enabled`、`loop_kiss_refine_min_id_gap` | `true`、`100` | ID 差大于 100 时才尝试 KISS 初值路径 |
| `barometer_enable` | `false` | 当前数据配置不使用气压高度 |
| `temp_result_save_folder` | `mid360_20261030` | 运行时结果保存在 `legkilo/result/mid360_20261030/` |

仓库中的 `mid360_private.yaml` 是另一份配置，使用 `lidar_type: 5` 的 Livox CustomMsg 输入，且关闭回环；两份配置不能混作同一个默认参数集。`mid360_20261030.yaml` 中保留了相机内外参，但当前 SLAM 主链只使用雷达和 IMU，相机参数不参与点云着色或地图优化。

需要区分四个“分辨率”：`voxel_grid_resolution` 是输入降采样尺度；`voxel_size` 是前端匹配地图尺度；后端子地图完成时使用硬编码的 **0.1 m**；导出界面的 `voxel resolution` 只影响勾选后的 `Single` / `Tiled` 再降采样。`tile size` 则是几十至几百米的文件分块边长。

## 5. 涉及的技术框架及职责

以下用途以实际源码调用为依据，编译依赖声明见 [`CMakeLists.txt`](../legkilo/CMakeLists.txt)。

| 框架 / 技术 | 在本项目中的职责 | 主要位置 |
| --- | --- | --- |
| C++17、CMake | SLAM 主体实现、依赖链接、编译选项 | `legkilo/CMakeLists.txt` |
| ROS 2：`rclcpp`、`ament_cmake`、Python launch；ROS 1：`roscpp`、catkin | 节点启动、传感器订阅、结果发布；编译时选择 ROS 版本 | `src/apps/`、`src/interface/`、`launch_ros2/` |
| ROS 消息、`pcl_conversions`、TF / TF2 | 点云、IMU、里程计、轨迹及坐标变换消息；Livox 自定义消息适配 | `ros_interface.cc`、`preprocess/lidar_processing.cc` |
| 自研 ESKF / IESKF | 惯性预测、激光观测更新、两阶段位姿精化与去畸变 | `frontend/KILO.cc`、`frontend/eskf.cc` |
| 自研高斯体素地图 | 平面拟合、子体素高斯统计、哈希索引、LRU 和匹配残差 | `frontend/gaussian_voxel_map.*` |
| Eigen | 位姿、四元数、矩阵运算、协方差与特征分解 | 前端、子地图、因子图和导出模块 |
| PCL | 点云容器、坐标变换、二进制压缩 PCD 读写；主链降采样使用自研 `VoxelGrid` | `common/pcl_types.h`、`submap.cc`、`slam_result_saver.cc` |
| Intel TBB | 体素键计算、排序、残差计算与 GICP 相关并行运算 | `gaussian_voxel_map.cc`、`voxel_grid.hpp`、`loop_closure.cc` |
| Ceres Solver | 子地图位姿图优化，包含里程计边、回环边和鲁棒核 | `backend/factor_graph/` |
| nanoflann | 根据子地图位置建立 KD-Tree，空间半径查询生成回环候选 | `loop_detector/euclidean_method.cc` |
| small_gicp | 子地图间 GICP 配准和几何验证 | `loop_closure/loop_closure.cc` |
| KISS-Matcher，可选 Quatro | 满足开关与 ID 间隔条件时提供另一组配准初值，再由 GICP 精化 | `loop_closure/loop_closure.cc` |
| Iridescence、ImGui、OpenGL | 实时三维显示、保存配置窗口、进度界面 | `viewer/` |
| yaml-cpp、CSV、Boost.Filesystem | 参数读取、配置快照、运行时索引、目录和导出管理 | `common/`、`core/slam/tool/` |
| glog、gflags | 日志和命令行配置文件参数 | `apps/leg_kilo_node_ros2.cc`、`common/glog_utils.hpp` |

这里的 NDT 是项目自定义的体素统计与残差实现；`.g2o` 是图快照输出格式，实际求解器是 Ceres。地图主链使用 PCD、CSV、YAML 文件，没有在该链路中接入关系型数据库、OctoMap 或 Nav2 二维 `map_server`。

## 6. 从启动到导出：源码执行顺序

### 6.1 启动与初始化

以 `ros2 launch legkilo mid360.py` 为例：

1. [`mid360.py`](../legkilo/launch_ros2/mid360.py) 启动 `legkilo_node`，默认从安装目录选择 `config/mid360_20261030.yaml`，通过 `--config_file` 传入。
2. [`leg_kilo_node_ros2.cc`](../legkilo/src/apps/leg_kilo_node_ros2.cc) 初始化 ROS 2、日志和 Viewer，再创建并初始化 `RosInterface`。
3. `RosInterface::initParamAndReset()` 读取话题、模式、外参及预处理参数，创建 `KILO` 和 `Backend`。前端创建 ESKF、初始化器、降采样器和体素地图；后端清理运行时目录、创建因子图，并按配置决定是否创建回环模块。
4. `Backend::start()` 启动后端线程；回环开启时启动回环线程。雷达、IMU 和可选运动学数据使用各自的 Executor / 线程接收。
5. 主循环调用 `RosInterface::run()`；同步包未就绪时返回，就绪后才执行一次前端处理。

### 6.2 传感器预处理与同步

代码入口：[`ros_interface.cc`](../legkilo/src/interface/ros2/ros_interface.cc)、[`lidar_processing.cc`](../legkilo/src/preprocess/lidar_processing.cc)。

```text
接收雷达消息
  → 按雷达类型解析点坐标、强度、逐点时间
  → 距离过滤、隔点采样、time_scale 时间单位换算
  → 确定扫描起止时间，雷达帧入缓存
  → IMU 或运动学数据进入各自缓存
  → syncPackage() 等待惯性数据覆盖扫描结束时刻
  → 组装 MeasGroup，交给 KILO::process()
```

上面的同步等待对应 LIO / KILO；LO 分支只取雷达帧。IMU 时间可由 `imu_time_offset` 修正。点云时间单位、时间偏移和外参错误可能先表现为匹配失败或地图重影，而非文件保存错误。

### 6.3 前端单帧执行

核心入口：[`KILO::process()`](../legkilo/src/core/slam/frontend/KILO.cc)。

| 顺序 | 执行函数 / 行为 | 地图作用 |
| --- | --- | --- |
| 1 | `VoxelGrid::filter()` | 缩减当前帧点数 |
| 2，首次 | 初始化重力、陀螺偏置和初始姿态，`initializeMap()` | 将首帧世界系高斯点插入地图，形成初始参考 |
| 3，后续帧 | 按逐点时间排序并分桶，消费更早的惯性消息，调用 `predictUpdatePoint()` | 查询已有体素，沿时间轴 ESKF 更新和去畸变 |
| 4，可选 | `backpropagate()`、`predictUpdateCloud()` | 统一点云表达后进行整帧迭代 ESKF 精化 |
| 5 | `GaussianVoxelMap::insertPoints()` | 将最终世界系高斯点插图，更新统计并淘汰超容量体素 |
| 6 | 组装 `ProcessResult` | 输出世界系、IMU 机体系、雷达系点云和匹配类型 |

第二阶段由 `enable_second_step_eskf` 控制。地图在本帧估计后再更新；后端是否把该帧选为关键帧，不影响前端正常插入该帧点。

### 6.4 前后端交接与子地图提交

`RosInterface::run()` 只处理有效的 `ProcessResult`，将 **`cloud_body`、当前 IMU 位姿、帧结束时间、匹配类型**传给 `Backend::addFrame()`。该方法加锁入队并通过条件变量唤醒后端，耗时的子地图与图优化在工作线程执行。

```text
Backend::workerLoop() 取出一批帧
  → 判断关键帧，记录逐帧信息
  → 关键帧调用 Submap::addFrame()，变换到局部坐标累积
  → 达到数量、距离、空闲或停止条件
  → finalizeCurrentSubmap()
     → setFinished(true, 0.1)：降采样并写局部 PCD
     → 纳入 finished_submaps_，发送显示数据
     → FactorGraph::addNode()，添加里程计边并 optimize()
     → 更新 origin_opti_、CSV 和 Viewer 位姿
     → 开启回环时投递优化位姿快照
     → releaseCloud()，清空当前子地图指针
```

后端采用的 `MedianRepresentative` 是自研采样模式。**当前 `filterMedian()` 实际取按体素键分组后的组内中间元素对应的输入点**；不能仅凭类名或旧注释把它解释为质心、坐标中位数或最近体素中心点。

### 6.5 回环和图优化的完整链路

因子图以已完成子地图为节点，参数为平移和单位四元数，首节点固定。新节点自动连接前一个和前前个节点，测量来自添加时保存的前端位姿，后者使用更大的标准差。Ceres 使用 `SPARSE_NORMAL_CHOLESKY`，当前设为单求解线程。

启用 `barometer_enable` 时，后端还可为子地图加入气压高度因子和偏置随机游走因子。高度观测先与建图参考系对齐，并经过时效与残差门限检查；高度残差使用 Huber 核。该约束作用于后端子地图位姿，当前默认 MID360 配置关闭此功能。接入方式见 [气压高度集成说明](BAROMETER_INTEGRATION_CN.md)。

```text
完成子地图后，Backend 投递最新位姿快照
  → LoopClosure 取最新快照，丢弃旧快照
  → nanoflann KD-Tree 找空间邻近子地图
  → 按 loop_min_id_separation 排除 ID 相隔过近的候选
  → 从磁盘读取候选两张局部 PCD
  → 根据当前相对位姿初值运行 small_gicp
  → 满足配置条件时另跑 KISS-Matcher + GICP
  → 检查收敛和源点云内点比例
  → Backend::fetchAndApplyLoopClosures() 拉取通过结果
  → 添加带 CauchyLoss 的回环边，再次优化
  → 回写子地图位姿、CSV 和显示结果
```

`loop_icp_fitness_threshold` 是**最小源点云内点比例**，不是误差分数。KISS 路径要求开关开启，且 ID 差**大于** `loop_kiss_refine_min_id_gap`；KISS 输出有效且内点数达标后，才用其初值再次跑 GICP。

优化更新的是整体摆放位置：

$$
p_W^{back} = T_{W S}^{back} p_S
$$

局部点云不因回环重写，因此这一步不能独立修复已经烘焙进同一子地图内部的局部形变。回环模块当前直接按路径读 PCD，没有实现常驻的回环点云 LRU 缓存。

若将 `loop_closure_enable` 设为 `false`，后端仍切分、保存子地图并运行里程计位姿图。仅保留由同一组前端位姿构造的里程计边时，缺少独立的闭环观测来纠正累计漂移；其他外部约束需按其开关另行考虑。

### 6.6 停止和导出

停止请求由主循环消费，调用 `RosInterface::stopSlam()`：撤销订阅、取消 Executor、等待传感器线程、停止后端。后端处理取出的帧队列、收尾当前非空子地图，并调用 `SLAMResultRecorder::flush()` 写出完整记录。

保存时 `SLAMResultSaver::run()` 顺序执行：

```text
prepareOutputFolder()：检查并清空输出目录
  → loadRuntimeRecords()：读取帧、子地图、回环索引和外参
  → copyConfigSnapshot()：复制配置到 configs/slam.yaml
  → saveTrajectories()：按选择生成轨迹
  → saveGlobalMap()：分派 Single / Tiled / Submap
  → saveSLAMRunningResults()：按选择复制局部子地图与编辑材料
  → writeDocuments()：生成 README.md、manifest.yaml
```

因此，导出全局地图来自局部 PCD 和后端位姿，不是将屏幕内容保存，也不是序列化前端体素数据。只停止 SLAM 不会自动生成三种全局地图文件，还需要完成导出操作。

## 7. 在本工作区如何运行与保存

终端应先加载已安装的 ROS 2 环境；尚未构建时，在工作区运行 `colcon build`，依赖和构建说明见 [README_CN.md](../README_CN.md)。

### 7.1 启动 MID360 建图

```bash
cd /home/x/workspace/austin_code/kilo_map_ws
source install/setup.bash
ros2 launch legkilo mid360.py
```

默认读取安装目录内的 YAML。若刚修改源码配置而未重新安装，应显式指定源码文件：

```bash
ros2 launch legkilo mid360.py \
  config_file:=/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/config/mid360_20261030.yaml
```

另一个终端启动真实雷达驱动，或播放对应 ROS 2 数据包。下面路径需要替换为真实数据包目录：

```bash
source /home/x/workspace/austin_code/kilo_map_ws/install/setup.bash
ros2 bag play /path/to/your_ros2_bag
```

确认 `/livox/lidar`、`/livox/imu`、消息类型、`time_scale` 和外参均与数据源匹配。当前默认配置订阅 PointCloud2，使用逐点 `timestamp` 的绝对纳秒值，转换时不再叠加消息头时间；若改用 Livox CustomMsg，应选相应配置并核对 `livox_driver_version`。初始化开始时保持静止。

### 7.2 查看后端地图

使用 `result/temp/` 的配置可直接运行：

```bash
ros2 launch legkilo backend_submaps.py
```

当前 `mid360.py` 默认将结果写入 `result/mid360_20261030/`，应直接运行工具并传入对应目录；现有 `backend_submaps.py` 没有声明 `result_dir` launch 参数：

```bash
ros2 run legkilo backend_submap_publisher --ros-args \
  -p result_dir:=/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/result/mid360_20261030 \
  -p frame_id:=camera_init \
  -p publish_period_sec:=1.0
```

在 RViz 选择 Fixed Frame `camera_init`，添加 PointCloud2 显示，订阅 `/backend/submaps_colored`；Durability 可设置为 Transient Local，以取得已发布的最近结果。

### 7.3 保存与结果检查

1. 停止继续输入数据，留出时间观察子地图及回环结果。
2. 点击 **File → Save Result** 并确认，等待日志出现 `Backend stopped`。
3. 选择本次专用输出目录，例如 `legkilo/result/export_mid360_01/`，注意该目录将被清空。
4. 勾选全局地图，选一种输出模式；需要地图和轨迹叠加时先统一选 IMU，并选 Backend 或 All 轨迹。
5. 如需后续调整子地图位姿，同时勾选运行结果保存。
6. 点击 **Save**，等待成功提示，核对 `manifest.yaml`、PCD 文件、索引路径和点数。

正常停止后，可检查运行时结果：

```bash
ls -lh /home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/result/mid360_20261030/
head -n 3 /home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/result/mid360_20261030/submaps.csv
```

使用其他运行时目录时，相应替换路径。下一次启动前，先保留需要的结果，避免后端初始化清空同一目录。

## 8. 地图显示与 ROS 发布的区别

内置 [`ViewerSlamInterface`](../legkilo/src/viewer/viewer_slam_interface.cc) 将已完成子地图以局部点云上传到 GPU，图优化后更新模型矩阵，CPU 点云上传后释放。当前帧和轨迹显示使用最近子地图计算的前后端对齐变换，所以 Viewer 与原始前端 ROS 输出可能不同。`Max Submaps Display` 默认 `-1`，限制旧子地图绘制对象，不会删除后端子地图和磁盘文件。

| 输出 | 内容 | 后端回环修正 |
| --- | --- | --- |
| `/Odometry`、`/path` | 前端 IMU 位姿和累计轨迹 | 不包含 |
| TF `camera_init → base` | 前端 IMU 位姿变换 | 不包含 |
| `/cloud_registered` | **当前帧**降采样世界系点云，并非完整历史地图 | 不包含 |
| `/backend/submaps_colored`，默认根命名空间下 | 独立工具按索引拼接的已完成子地图 | 使用最新后端位姿 |

[`backend_submap_publisher_ros2.cc`](../legkilo/src/apps/backend_submap_publisher_ros2.cc) 默认每 1 s 检查一次 `submaps.csv` 修改时间，变化时重读所有记录和 PCD，按优化位姿变换、着色、全量合并后发布。QoS 为 reliable、transient_local、KeepLast(1)。主节点与发布工具通过文件共享结果。

该工具不包含尚未完成的当前子地图，也不按 tile 动态加载。大地图时，全量拼接的内存和读盘开销仍随点数增长。RViz 即使累积显示 `/cloud_registered`，也不会在后端回环后自动重排已经接收的历史点。

## 9. 当前实现边界与排查要点

地图使用和排查时需要区分以下实现边界：

1. **停止不保证排空所有异步回环。**`Backend::stop()` 先等待后端线程，再停止回环线程；最后一次检测中或尚未消费的验证结果不保证全部入图。最终保存前应观察结果稳定。
2. **索引不是事务快照。**CSV 以截断重写方式刷新，独立发布器检查修改时间；运行中跨进程读取可能遇到文件更新窗口。
3. **PCD 写失败不一定阻止后端提交。**`savePCD()` 返回失败，但 `setFinished()` 未将其升级为后端失败。因此有索引不等于 PCD 一定可读，导出失败时需检查磁盘、路径和写盘日志。
4. **内存并非全面固定。**前端父体素和导出活跃块有容量策略，后端元信息、逐帧记录、位姿图及显示资源仍可能随运行增长。
5. **离线图参数需要核对。**`factor_graph.g2o` 当前将平方根信息矩阵写到通常约定为信息矩阵的位置；用于外部重新优化前需转换。`slam_runtime/graph_summary.yaml` 写出的旧式 `*_factor_weight` 字段与当前 `FactorGraph` 实际读取的 sigma / multiplier 参数不完全对应，准确复现应以配置快照和 `factor_graph.cc` 为准。
6. **导出不是恢复检查点。**局部 PCD 可以读取，tile 可按块管理，但主链未提供用导出地图恢复 ESKF、前端体素统计和原会话的流程。`slam_runtime` 是离线编辑材料；定位加载、续建和二维导航地图转换需要另行接入。
7. **点云清理范围。**当前主链包含输入裁剪、降采样和异常匹配降权，没有独立的地面分割、语义分割或动态物体识别剔除流程。需要清除最终地图中的行人、车辆等残影时，应另行接入对应点云处理。

排查顺序建议为：输入时间与外参 → 前端有效匹配 → 子地图 PCD → 后端位姿和回环 → 导出坐标及索引。这样可以定位问题发生在哪一层。

## 10. 源码阅读入口

| 问题 | 文件与关键函数 |
| --- | --- |
| 节点怎么启动、响应停止？ | [`leg_kilo_node_ros2.cc`](../legkilo/src/apps/leg_kilo_node_ros2.cc)：`main()` |
| 数据如何同步、交给后端？ | [`ros_interface.cc`](../legkilo/src/interface/ros2/ros_interface.cc)：`syncPackage()`、`run()`、`stopSlam()` |
| 前端何时查图、插图？ | [`KILO.cc`](../legkilo/src/core/slam/frontend/KILO.cc)：`process()`、`initializeMap()`、`predictUpdatePoint()`、`predictUpdateCloud()` |
| 体素匹配和 LRU 怎么实现？ | [`gaussian_voxel_map.h`](../legkilo/src/core/slam/frontend/gaussian_voxel_map.h)、[`.cc`](../legkilo/src/core/slam/frontend/gaussian_voxel_map.cc)：`insertPoints()`、`build*Residual()` |
| 降采样具体选哪个点？ | [`voxel_grid.hpp`](../legkilo/src/common/voxel_grid.hpp)：`filterMedian()`、`filterRandomPerVoxel()` |
| 关键帧、子地图怎么切分？ | [`backend.cc`](../legkilo/src/core/slam/backend/backend.cc)：`workerLoop()`、`isKeyFrame()`、`isSubmapFinished()`、`finalizeCurrentSubmap()` |
| 局部点云怎么变换、保存、释放？ | [`submap.cc`](../legkilo/src/core/slam/backend/submap.cc)：`addFrame()`、`setFinished()`、`savePCD()`、`releaseCloud()` |
| 因子图怎么建和优化？ | [`factor_graph.cc`](../legkilo/src/core/slam/backend/factor_graph/factor_graph.cc)：`addNode()`、`addOdometryEdgesForNewestNode()`、`addLoopClosureEdge()`、`optimize()` |
| 回环如何找候选、验证？ | [`euclidean_method.cc`](../legkilo/src/core/slam/backend/loop_closure/loop_detector/euclidean_method.cc)：`detectLatest()`；[`loop_closure.cc`](../legkilo/src/core/slam/backend/loop_closure/loop_closure.cc)：`workerLoop()`、`verify()` |
| 索引什么时候写？ | [`slam_result_recorder.h`](../legkilo/src/core/slam/tool/slam_result_recorder.h)：`flushBackendState()`、`flush()` |
| 保存选项如何进入导出器？ | [`save_slam_result_modal.cc`](../legkilo/src/viewer/viewer_modal/save_slam_result_modal.cc)：`run()` |
| 全局地图、轨迹怎样生成？ | [`slam_result_saver.cc`](../legkilo/src/core/slam/tool/slam_result_saver.cc)：`save*GlobalMap()`、`buildBackendTrajectory()`、`makeGlobalMapTransform()` |
| 分块读写如何管理？ | [`tiled_map.cc`](../legkilo/src/core/slam/tool/tiled_map.cc)：`loadTile()`、`flushTile()`、`releaseTile()`、`writeIndex()` |
| 如何显示优化结果？ | [`viewer_slam_interface.cc`](../legkilo/src/viewer/viewer_slam_interface.cc)：`updateFinishedSubmapPose()`、`refreshDrawables()`；[`backend_submap_publisher_ros2.cc`](../legkilo/src/apps/backend_submap_publisher_ros2.cc)：`publishIfUpdated()` |

进一步学习算法可参阅 [前端学习指南](FRONTEND_LEARNING_GUIDE_CN.md) 和 [后端学习指南](BACKEND_LEARNING_GUIDE_CN.md)。仓库保留了 `common/pcd_saver.hpp` 批量点云保存工具，但当前 `legkilo/src` 主链没有实例化调用；本文地图保存流程以 `Submap + SLAMResultRecorder + SLAMResultSaver` 为准。
