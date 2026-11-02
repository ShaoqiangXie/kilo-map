# 气压高度传感器集成（ROS 2 Humble）

## 融合位置的选择

当前实现选择在 **Ceres 后端子地图位姿图** 中加入高度因子，适合改善最终地图和后端轨迹的垂直漂移。
气压高度可受环境气压、温度及气流影响，不能直接视作长期不漂移的绝对海拔。
[PX4 的气压计偏置说明](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf#barometer-bias-compensation)
也强调温度与环境气压漂移，并利用独立高度参考估计偏置。

| 方面 | IESKF 前端融合 | 当前的后端融合 |
| --- | --- | --- |
| 直接受益的输出 | 实时位姿、速度、局部建图 | 已完成子地图、全局地图、导出的后端轨迹 |
| 所需改动 | 扩展状态、协方差、传播和观测模型；处理迭代与去畸变时序 | 增加高度观测与偏置因子，复用现有优化管线 |
| 主要优势 | 在激光垂直方向退化时及时约束状态 | 可联合回环调整历史位姿，易于检查偏置和残差 |
| 主要限制 | 气压异常会直接影响前端状态和局部地图 | 无法修复单个子地图内部已经产生的形变，也不改变实时前端里程计 |

这个选择基于当前代码的子地图后端结构。如果首要目标是楼梯、长走廊退化时的实时垂直稳定，
下一步应考虑把气压偏置作为新状态加入 IESKF，并完成传播及一致性验证。
同一观测若已融入前端，再在后端作为独立观测使用，会重复计算信息；需要处理二者的相关性。

## 文件与数据流

- `height_sensor_driver/`：从相邻 `pressure_sensor` 工作空间复制的源代码，保留协议解析、配置指令、断线重连和原话题。
- `legkilo/src/common/barometer.hpp`：带时间戳高度缓存与因果时间关联。
- `legkilo/src/interface/ros2/ros_interface.*`：Sensor Data QoS 订阅，检查 frame、有限值及单调时间戳，把高度随激光帧交给后端。
- `legkilo/src/core/slam/backend/backend.*`：每个子地图选取一个代表观测，计算传感器在该子地图中的位置。
- `legkilo/src/core/slam/backend/factor_graph/barometer_factor.h`：标量高度因子和偏置随机游走因子。
- `legkilo/config/mid360_barometer.yaml`、`legkilo/launch_ros2/mid360_barometer.launch.py`：开启融合的示例配置和联合启动。

新增 `/height_sensor/height_stamped`，类型为 `geometry_msgs/msg/PointStamped`：
`point.z` 为模块高度，单位 m，向上为正；x/y 不使用。它只是带 header 的高度标量容器，
不是可直接进行 TF 变换的完整三维位置。header 与同条串口记录的 FluidPressure 消息一致。
`/height_sensor/height` 和 `/height_sensor/pressure` 继续发布，但融合只使用前者的带时间戳版本，
不把由同一压力计算的模块高度与原始气压重复融合。

驱动协议没有硬件采样时间；时间戳为有效记录的主机接收时刻，存在未知的采样和串口传输延迟。
软件固定发布周期不会改写这个时间戳。
采用 `corrected_time = receive_stamp + barometer_time_offset`，因此正偏移把观测时间向后移动。
关联选择不晚于激光扫描结束的最新高度；超过 `barometer_max_age` 则跳过，数据缺失时继续原 SLAM。
没有等待或外推高度，也不使用未来数据。采样与位姿的时间差通过增大高度噪声近似处理。
融合假设所有传感器时间戳属于同一时基；bag 回放和硬件使用必须满足这一条件。

## 观测模型

设子地图节点位姿为 $T_{WS}=(R_{WS},t_{WS})$，被选中帧的前端位姿为 $T_{WI}$，
气压计在 IMU 系的位置为 $p_{IB}$。气压计在子地图中的位置为：

$$
p_{SB}=T_{WS,\mathrm{frontend}}^{-1}T_{WI}p_{IB}
$$

高度预测来自世界系竖直分量，并加入该子地图的偏置 $b_k$：

$$
r_{h,k}=\frac{e_z^T(t_{WS,k}+R_{WS,k}p_{SB,k})+b_k-(h_k-d)}{\sigma_{h,k}}
$$

其中 $h_k$ 是模块报告高度；$d$ 用第一次有效关联时的前端预测高度确定，
将模块任意零点对齐到建图坐标系。它不是海平面标定。
第一次观测的偏置固定为零，后续偏置联合优化。相邻有效观测之间的偏置约束为：

$$
r_{b,k}=\frac{b_k-b_{k-1}}{q_b\sqrt{t_k-t_{k-1}}}
$$

$q_b$ 对应 `barometer_bias_random_walk`，单位 m/√s；跨越缺测区间时按真实时间差放宽。
高度观测标准差随时间关联误差增大：

$$
\sigma_{h,k}=\sqrt{\sigma_h^2+\left(v_{z,\max}\left(t_{\mathrm{frame}}-t_{\mathrm{sample}}\right)\right)^2}
$$

高度因子使用 Huber 鲁棒核，归一化前创新超过 `barometer_max_residual` 时直接拒绝。
每个子地图最多一个高度因子，同一传感器时间戳也不会被重复加入不同节点。
这减少了密集、相关气压观测造成的过度置信；并不保证不同子地图的气压噪声完全独立。
观测通常来自子地图首帧；首帧缺测时可使用后续帧，坐标计算包含帧到子地图的变换。
如果选中的代表观测被图层异常值门限拒绝，这个子地图不再补选其它观测。

**可观性限制：** 只有激光/IMU 和气压计时，缓慢的真实高度变化、激光高度漂移和气压偏置
不能在所有场景中完全分离；随机游走模型是一个权衡，不能消除这种歧义。
回环或其它独立高度参考能帮助区分它们。强气流和突变气压也不能仅靠偏置模型保证补偿。

## 编译与启动

已有本工作空间消息包编译结果时：

```bash
source /opt/ros/humble/setup.bash
cd /home/x/workspace/austin_code/kilo_map_ws
source install/setup.bash
colcon build --packages-select height_sensor_driver legkilo --cmake-args -DLEGKILO_BUILD_TESTS=ON
source install/setup.bash
ros2 launch legkilo mid360_barometer.launch.py
```

全新工作空间可以用 `colcon build --packages-up-to legkilo --cmake-args -DLEGKILO_BUILD_TESTS=ON`。
已有 build 目录时保持原来的安装方式，避免在同一个 build 目录切换普通安装和 `--symlink-install`。
联合启动不启动雷达驱动；需保持原有雷达、IMU 数据源运行。

首先修改 `height_sensor_driver/config/height_sensor.yaml` 中的串口路径；
再测量并填写 `mid360_barometer.yaml` 的 `barometer_position_imu`。
此向量是“IMU 原点到气压计”的位置，在 IMU 坐标系表达，单位 m。
默认全零只是假定两者同点，不代表已测得外参。
气压计不需要方向外参；俯仰、横滚对其安装高度的影响已通过杆臂位置参与因子。

自定义配置或只回放已有数据：

```bash
ros2 launch legkilo mid360_barometer.launch.py \
  height_config:=/绝对路径/height_sensor.yaml \
  config_file:=/绝对路径/slam.yaml

ros2 launch legkilo mid360_barometer.launch.py start_height_sensor:=false use_sim_time:=true
ros2 bag play /绝对路径/记录 --clock
```

回放需包含带时间戳高度话题、激光和 IMU；同时使用当前串口高度与旧 bag 时间戳不能正确关联。
时间回退时重启本次建图，不复用旧地图与高度基准。
现有配置未配置 `barometer_enable` 时默认关闭；示例配置设为 true。
开启融合要求 `sensor_type` 为 LIO/KILO 且 `init_type: 2`，让建图 z 轴与重力方向对齐。
按原流程在开机初始化阶段保持静止。运行期间不要硬件置零或改变软件高度偏移；若改变，重启建图。
本次新增订阅接入 ROS 2；ROS 1 接口保持原行为。

## 参数与检查

| 参数 | 示例值 | 含义 |
| --- | --- | --- |
| `barometer_topic` | `/height_sensor/height_stamped` | 带时间戳的模块高度 |
| `barometer_frame_id` | `height_sensor_link` | 必须与驱动输出 frame 一致 |
| `barometer_max_age` | 0.2 s | 最新过去观测的最大允许年龄 |
| `barometer_height_sigma` | 0.5 m | 高度标准差初值，需要实测调参 |
| `barometer_bias_random_walk` | 0.02 m/√s | 越大越容许气压慢漂移，绝对高度约束也越弱 |
| `barometer_loss_scale` | 2.0 | Huber 转折点，以归一化残差为单位 |
| `barometer_max_residual` | 10 m | 加因子前的创新拒绝门限；过小也会拒绝真实的大幅里程计漂移 |
| `barometer_max_vertical_speed` | 2 m/s | 用于关联时间差的噪声膨胀，不是速度测量或实际运动限制 |

先采集静止记录和已知楼层高差，检查高度正负号、噪声、延迟和慢漂移，再调整权重。
当前数值是可运行初值，不是传感器标称精度，也没有经过本机实物标定。
`Added barometer factor` 日志说明观测进入了优化；`No synchronized barometer height` 表示本帧跳过了高度。

每次后端优化写出 `legkilo/result/<temp_result_save_folder>/barometer_factors.csv`，
包含节点 ID、观测时间、原始/对齐高度、优化后的传感器高度、偏置、未归一化残差和标准差。
`factor_graph.g2o` 仅包含已有 SE3 顶点与相对位姿边，不能完整重放新增的标量高度/偏置模型；
CSV 是诊断快照。配置文件仍按现有流程保存在结果目录中。

**观察融合效果应查看后端子地图和导出的 BACKEND 轨迹。**
实时 `/Odometry`、`/path` 和 `/cloud_registered` 仍来自前端，不显示后端高度修正。
当前子地图完成后才优化，子地图内部按刚体修正；需要更及时的后端修正时可适当减小子地图规模。

## 软件验证

```bash
source /opt/ros/humble/setup.bash
cd /home/x/workspace/austin_code/kilo_map_ws
ROS_LOG_DIR=/tmp/legkilo_barometer_ros_logs \
  PYTHONPATH="$PWD/src/kilo-map/height_sensor_driver:$PYTHONPATH" \
  python3 -m unittest discover -s src/kilo-map/height_sensor_driver/test -v
ctest --test-dir build/legkilo -R barometer_fusion --output-on-failure
```

驱动测试使用 Linux 虚拟串口和真实 ROS 发布/订阅，覆盖拆包、10 Hz 发布、指令、重连及高度/气压时间戳一致性。
C++ 测试覆盖无数据、过期/未来/乱序数据、旋转杆臂及 AutoDiff 雅可比、初始高度对齐、异常值拒绝、
重复观测、关闭融合和合成位姿图的高度漂移修正。虚拟串口及合成轨迹不能代替实物和真实建图数据验收。
