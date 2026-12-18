# 前端配准实时输出

启动 `legkilo_node` 后，可视化窗口默认显示 **Frontend Registration** 面板。
关闭面板后，可通过 **View → Frontend Registration** 重新打开。
实时传感器输入和窗口内的 Rosbag Playback 都会驱动该面板；ROS1、ROS2 接口均已接入。

## 显示内容

- 概览：帧号、扫描结束时间、扫描时长、前端处理耗时、原始/降采样点数、最终匹配点数和匹配率。
- **Registration**：两阶段 P2P/NDT 数量、IESKF 迭代次数与收敛状态、残差中位数/P95、鲁棒权重均值、非有限值计数、信息矩阵最小特征值、IMU/KinImu 输入与剩余数量。
- **Pose**：前端世界坐标系下的机体位置、欧拉角、速度，以及相对上一有效帧的平移/旋转变化。
- **History**：最近 300 帧的匹配率、P2P/NDT 残差 P95 和前端处理耗时曲线，横轴为前端帧号。

当前扫描沿用三维视图中的着色：P2P 为橙色，NDT 为红色，未参与匹配的点为白色。
面板中的位姿来自前端自身，三维视图还可能叠加后端对子图的位姿修正。

## 数值含义

最终匹配率为 `(P2P 点数 + NDT 块数) / 降采样点数`，每个 NDT 块对应一个匹配点的三维约束。
启用第二阶段时，最终统计取第二阶段最后一次线性化结果；关闭第二阶段时，取第一阶段各时间桶的汇总结果。
残差经过噪声归一化，数值单位不是米，也不是最终状态重新匹配后的几何误差。

首帧只初始化地图，匹配率与残差显示为 `N/A`。
后续没有有效约束的帧显示零匹配率，残差显示为 `N/A`。
缺失残差在曲线中保留空缺，不使用上一帧的数值填充。
状态栏区分数据未就绪、地图初始化、无有效匹配、非有限残差、迭代达到上限和正常配准。
“Registered”表示当前帧有匹配且未触发上述状态，不等同于轨迹精度保证；仍需结合残差、匹配率和点云观察。

前端处理耗时覆盖 `KILO::process()` 的计算至输出快照生成，不包含接口层同步/发布、后端优化、GUI 渲染和帧末日志/CSV 写入。
“Last update”显示距最近一次收到前端结果的墙钟时间，暂停回放后数值继续增加，配准结果保持可查看。

## 接入结构

`KILO::process()` → `ProcessResult::registration` → ROS 接口 → `FrontendRegistrationPanel`。

轻量快照定义在 `common/frontend_registration_result.h`；显示模块位于 `viewer/frontend_registration_panel.h/.cc`。
界面使用独立互斥量复制快照，只保留标量结果和有界历史，不复制点云，也不经过 GUI 任务队列。
即使 `frontend_diagnostic_print` 和 `frontend_diagnostic_csv` 都关闭，实时统计仍可使用。
无效帧在接口提前返回之前送入面板，避免界面继续显示上一帧的成功状态。

## 编译运行

在工作空间根目录执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select legkilo --parallel-workers 1
source install/setup.bash
ros2 launch legkilo mid360.py
```

重新启动节点后即可看到新面板。使用其他传感器配置时，沿用对应的 launch 文件即可。

回归测试覆盖关闭日志/CSV 后的 P2P、NDT、单阶段与双阶段配准，初始化、无效输入、无重叠点云、有界历史及无窗口 UI 渲染：

```bash
colcon build --packages-select legkilo --cmake-args -DLEGKILO_BUILD_TESTS=ON
ctest --test-dir build/legkilo -R frontend_registration_output --output-on-failure
```
