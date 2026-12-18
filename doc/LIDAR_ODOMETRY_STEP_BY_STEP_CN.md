# kilo-map 雷达里程计详细学习手册

本手册围绕一个问题展开：一帧雷达点和 IMU 数据进入程序后，怎样一步步变成当前位姿，再计算相邻帧的位移。主线是当前工作区的 LIO 模式，贯穿案例是三个一般三维点、两个倾斜平面约束和一个 NDT 约束，并配有可运行的 C++17 与 Eigen 示例。

阅读时不需要先背下全部滤波公式。先分清“点坐标、机体状态、时间增量、估计误差、更新修正量”，再理解矩阵每一行描述的关系，最后把数字代进去。文中的数学推导、示例假设和代码实际行为分别注明，避免把教学取值误认为固定算法常数。

本文按当前工作区源码整理，核对日期为 2026 年 11 月 24 日。源文件位于项目 `doc/`，对应副本默认同步到 `/home/x/workspace/md_file/documents/kilo-map/doc/`，相关示例和插图保持相对目录结构。生产源码链接指向当前项目的绝对路径，便于从副本中跳回代码；示例和插图使用相对路径。

2026 年 11 月 26 日补入第 25 节，逐条收录初版之后的 9 个技术追问，保留提问原句、截图中的公式背景、符号解释、推导、实际数值与代码对应。原有章节和历次问题索引继续保留。

2026 年 12 月 2 日补入第 26 节，收录当天关于鲁棒协方差、新息构造、五维新息到位姿修正，以及 H、P、S、K 含义的 8 个追问，并补齐问题索引。

建议在 VS Code 中打开本文件，按 `Ctrl+Shift+V` 查看预览。先按第 1.2 节选择阅读路线；需要回查时使用下方目录或第 23 节的问题索引。最近追问可直接从第 25、26 节开始读。

本手册目录：

- [1 学习路线和最终目标](#s1)
- [2 先用 CMake 和 make 跑通 C++ 例子](#s2)
- [3 从传感器输入到位移的完整处理流程](#s3)
- [4 必须先掌握的数学和符号](#s4)
- [5 坐标系与真正的点到面距离](#s5)
- [6 分清时间增量估计误差和滤波修正](#s6)
- [7 为什么误差状态分成八个三维块](#s7)
- [8 P 的八个对角块和示例初值](#s8)
- [9 运动预测初始化与 IMU 观测](#s9)
- [10 完整 F 矩阵与每一块的推导](#s10)
- [11 Q 的含义和速度参数为什么取 20](#s11)
- [12 从测距测角误差推导单点协方差](#s12)
- [13 地图平面和 NDT 参数从哪里来](#s13)
- [14 从点到平面距离得到一行观测](#s14)
- [15 从 NDT 三维误差得到三行观测](#s15)
- [16 为什么三个点组装出五行六列](#s16)
- [17 从误差最小化推导滤波更新](#s17)
- [18 数据同步与两阶段更新的工程顺序](#s18)
- [19 三个三维点的完整数值演算](#s19)
- [20 每帧位移到底怎样计算和输出](#s20)
- [21 其他模式与附加观测](#s21)
- [22 对照代码调试与验证](#s22)
- [23 历次提问索引](#s23)
- [24 练习答案与学习检查](#s24)
- [25 最近追问逐条详解](#s25)
- [26 新息与卡尔曼更新的八个追问](#s26)

<a id="s1"></a>

## 1 学习路线和最终目标

<a id="s1-1"></a>

### 1.1 最终要得到什么

前端维护 IMU 原点的世界位置和姿态。第 $k$ 帧处理结束时，读取 $R_k,p_k$，形成位姿：

$$
T_{WI,k}=
\begin{bmatrix}
R_k&p_k\\
0&1
\end{bmatrix}
$$

其中 $R_k$ 把 IMU 系向量旋转到世界系，$p_k$ 是 IMU 原点在世界系中的位置。相邻有效帧的世界系位移为：

$$
\Delta p_{I,k}^W=p_k-p_{k-1}
$$

点到平面的误差帮助估计 $R_k,p_k$；它不直接等于整帧位移。滤波器一次求出的 $\widehat{\delta p}$ 是对当前预测位置的校正，也只是一帧计算中的一个组成部分。

贯穿案例最终得到：

| 结果 | 数值 |
| --- | --- |
| 最终 IMU 世界位置 | $(0.320855204,-0.125777842,0.402681933)$ m |
| IMU 原点帧间位移 | $(0.070855204,0.024222158,0.002681933)$ m |
| IMU 原点位移长度 | 约 7.493 cm |
| 雷达原点位移长度 | 约 7.468 cm |
| 第二阶段迭代 | 两次后满足本例收敛条件 |

两个原点的位移略有不同，是因为外参平移非零，转动也会带动雷达原点移动。第 20 节将完整计算这个区别。

<a id="s1-2"></a>

### 1.2 按基础选择阅读路线

| 阅读路线 | 顺序 | 应达到的目标 |
| --- | --- | --- |
| 先运行再理解 | 第 2、3、19、20 节 | 能运行例子，区分输入、修正量和最终位移 |
| 补齐数学基础 | 第 4～11 节 | 能解释协方差、八个状态块、完整 F 和 Q |
| 学会构造激光约束 | 第 5、12～17 节 | 能从一个点写出误差、雅可比、白化和矩阵堆叠 |
| 对照工程源码 | 第 3、9、18、21、22 节 | 能找到数据组装、时序推进、两阶段更新和输出位置 |
| 回查自己的疑问 | 第 23 节 | 从历次问题直接跳到相应解释 |
| 补齐最近追问 | 第 25.1～25.10 节 | 逐条理解坐标、方差、Cholesky 白化和 NDT 雅可比 |
| 理解新息与滤波更新 | 第 26.1～26.9 节 | 从点云与地图构造新息，区分 H、P、V、S 和 K，理解五个新息怎样修正位姿 |
| 检查是否理解 | 第 24 节 | 独立完成小计算，再核对答案 |

第一次阅读可以暂时跳过法向协方差的特征向量微分、完整贝叶斯推导等进阶段落。它们保留在对应章节中，不影响先跑通主线。

<a id="s1-3"></a>

### 1.3 四类数值必须分清来源

| 类别 | 例子 | 数字从哪里来 |
| --- | --- | --- |
| 源码默认参数 | `vel_process_cov` 默认 20 | 程序读取配置时提供的回退值 |
| 当前配置参数 | 测距标准差 0.04 m、测角标准差 0.1° | 当前 YAML 的 `dept_err`、`beam_err` |
| 教学假设输入 | 示例的上一帧协方差、两个平面的参数协方差 | 为完整演算设置，不能据此认定所有数据都应使用它 |
| 计算结果 | 平面距离 −0.04 m、5×6 的 H、最终位移 | 将输入代入公式，由程序算出 |

“为什么是 20”和“为什么是八个块”是不同层次的问题：20 是一个参数取值；八个块由本项目误差状态的定义决定。

<a id="s2"></a>

## 2 先用 CMake 和 make 跑通 C++ 例子

<a id="s2-1"></a>

### 2.1 文件各自负责什么

| 文件 | 用途 |
| --- | --- |
| [inclined_planes_numeric.cpp](examples/inclined_planes_numeric.cpp) | 独立 C++ 例子，包含全部数值计算、中文输出和自检 |
| [CMakeLists.txt](examples/CMakeLists.txt) | 设置 C++17，寻找 Eigen，创建可执行目标和 CTest 自检 |
| [COLCON_IGNORE](examples/COLCON_IGNORE) | 将教学目录标记为独立例子，供手动 CMake 构建 |
| [inclined_planes_result.json](examples/inclined_planes_result.json) | 全部参考中间数值，便于回看矩阵中的某一个元素 |
| [inclined_planes_numeric.py](examples/inclined_planes_numeric.py) | 同一案例的 Python 参考实现 |
| [frame_update_numeric.py](examples/frame_update_numeric.py) | Python 参考实现使用的辅助函数及较简单的旧案例 |

C++ 例子仅依赖 Eigen 和标准库，编译时不需要启动 ROS、接入真实雷达或运行 Python。当前环境可使用系统安装的 Eigen3 CMake 配置。

<a id="s2-2"></a>

### 2.2 使用 cmake .. 和 make

在项目源目录中：

```bash
cd /home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/doc/examples
mkdir -p build
cd build

cmake .. -DCMAKE_BUILD_TYPE=Release
make -j2

./inclined_planes_numeric
```

这里的 `..` 指向 `doc/examples`，也就是 `CMakeLists.txt` 所在目录。`build` 保存编译文件和可执行程序；实际阅读和修改的是上一层的 `.cpp` 文件。

后续修改 C++ 源码，在同一个 `build` 中重新运行：

```bash
make -j2
./inclined_planes_numeric
```

从默认副本目录运行时，将第一行换成：

```bash
cd /home/x/workspace/md_file/documents/kilo-map/doc/examples
```

其他步骤相同。目录内已有 CMake 缓存时，应继续在其原有源目录对应的构建目录中构建。

<a id="s2-3"></a>

### 2.3 自检和结果导出

程序运行时已经执行数值自检，也可以从当前 `build` 目录通过 CTest 调用：

```bash
ctest --output-on-failure
```

导出全部中间矩阵：

```bash
./inclined_planes_numeric --json /tmp/inclined_planes_cpp.json
```

输出分六步：上一帧与预测、三点坐标与倾斜平面、NDT 与五行观测、第一阶段更新、第二阶段迭代、最终点云和位移。

先记录下面三行，暂时不用理解每个矩阵：

```text
最终 IMU 位置 [m]：0.320855204  -0.125777842  0.402681933
IMU 位移长度 [m] = 0.074929071
雷达位移长度 [m] = 0.074675920
```

<a id="s2-4"></a>

### 2.4 如何读这份 C++ 源码

从 [run()](examples/inclined_planes_numeric.cpp#L405) 看调用顺序，再进入具体函数：

```text
main
  └─ run
      ├─ makeInputs
      │   └─ predict
      ├─ assemble
      ├─ checkLinearization
      ├─ pointGain
      ├─ State::plus
      ├─ 反投影
      ├─ 第二阶段循环
      │   ├─ assemble
      │   ├─ informationGain
      │   ├─ State::minus
      │   └─ State::plus
      └─ 计算最终点云、位移和转角
```

前半部分是计算，`printResult()` 和 JSON 输出函数只负责展示。学习滤波时先读 `run()`、`assemble()` 和两个增益函数即可。

**动手检查：**找到 `obs.pt_h.resize(5, 6)`，确认源码确实组装五行六列；找到 `in.normals`，确认两个法向的 xyz 分量都非零。

<a id="s3"></a>

## 3 从传感器输入到位移的完整处理流程

<a id="s3-1"></a>

### 3.1 程序究竟在估计什么

已有地图里有墙面、地面、墙角和其他结构。新一帧雷达测量的是这些物体相对雷达的坐标。程序要寻找当前传感器位姿，使新点放到世界系后与历史地图相符，同时兼顾 IMU 给出的运动信息。

一帧并非一个瞬间：不同点在不同时间采集。因此流程同时要处理“扫描中途怎么运动”和“当前参考时刻整体位姿是什么”。

<a id="s3-2"></a>

### 3.2 三处组装不要混为一处

| 层次 | 组装内容 | 主要位置 |
| --- | --- | --- |
| 传感器数据包 | 一帧点云、起止时间、IMU 或足式数据队列 | [RosInterface::syncPackage](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/interface/ros2/ros_interface.cc#L403) |
| 滤波观测 | 匹配后的创新 z、雅可比 H、观测方差 V | [predictUpdatePoint](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L565)、[predictUpdateCloud](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L724) |
| 对外结果 | 点云、匹配统计、最终位姿以及 ROS 消息 | [KILO::process](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L1003)、[RosInterface::run](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/interface/ros2/ros_interface.cc#L522) |

`MeasGroup` 是原始传感器同步包；`ObsShared` 是数学求解所需的观测包；`ProcessResult` 是本次处理结果。它们的职责不同。

<a id="s3-3"></a>

### 3.3 常规帧的一条主链

```text
雷达回调 → 解析与过滤 → lidar_cache
IMU 回调 → 时间修正   → imu_cache
                    ↓
              syncPackage
                    ↓
                MeasGroup
                    ↓
          KILO::process 降采样
                    ↓
       按逐点时间排序并分时间桶
                    ↓
      更早的 IMU 预测与观测更新
                    ↓
     当前桶预测 → 匹配地图 → 激光更新
                    ↓
        统一参考系，整帧 IESKF
                    ↓
       更新地图，得到最终 R 和 p
                    ↓
   发布位姿、送后端、计算相邻帧位移
```

首个有效包走初始化分支：估计重力方向与陀螺偏置、建立首帧地图，然后返回。首帧不执行普通帧的两阶段匹配。

<a id="s3-4"></a>

### 3.4 当前默认启动配置

[mid360.py](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/launch_ros2/mid360.py) 默认加载 [mid360_20261030.yaml](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/config/mid360_20261030.yaml)。当前主线为 `sensor_type: LIO`，读取 `/livox/lidar` 和 `/livox/imu`，点云采用类型 3 的绝对逐点时间戳解析分支。

外参的实际代码方向为雷达到 IMU：

$$
b=R_es+t_{IL}
$$

当前 YAML 的外参旋转是单位阵，而贯穿数值例子使用非单位外参旋转，以展示一般情形。两者的角色需要区分。

<a id="s4"></a>

## 4 必须先掌握的数学和符号

<a id="s4-1"></a>

### 4.1 标量向量矩阵分别表示什么

| 对象 | 例子 | 尺寸与意义 |
| --- | --- | --- |
| 标量 | 一个点到面的有符号距离 | 1 个数 |
| 三维向量 | 点坐标、速度、平面法向 | 3×1 |
| 旋转矩阵 | R | 3×3，改变向量的表达方向 |
| 单点协方差 | ΣL | 3×3，描述一个点的 xyz 误差 |
| 状态协方差 | P | 24×24，描述完整状态误差 |
| 状态转移雅可比 | F | 24×24，描述误差如何随时间传播 |
| 激光雅可比 | H | M×6，描述各条几何误差受六个运动分量的影响 |

同样是 3×3 的矩阵，也可能代表完全不同的东西。先看定义和单位，再做乘法。

<a id="s4-2"></a>

### 4.2 点积为什么能计算投影

单位方向 $n$ 与位移向量 $d$ 的点积：

$$
n^Td=n_xd_x+n_yd_y+n_zd_z
$$

得到的是位移沿 $n$ 方向的带符号分量。它是一个数，而不是三维位移。这正是点到平面距离的基础。

<a id="s4-3"></a>

### 4.3 外积与投影矩阵

对单位向量 $u$：

$$
uu^T=
\begin{bmatrix}
u_x^2&u_xu_y&u_xu_z\\
u_yu_x&u_y^2&u_yu_z\\
u_zu_x&u_zu_y&u_z^2
\end{bmatrix}
$$

它是沿 $u$ 的投影矩阵。任意向量 $v$ 经过 $uu^T$ 后，只保留沿 $u$ 的分量；$I_3-uu^T$ 则保留垂直 $u$ 的分量。

这两个矩阵会分别出现在激光测距误差与测角误差的协方差中。不要把 $uu^T$ 误读成向量长度：$u^Tu=1$ 是一个标量，$uu^T$ 是一个 3×3 矩阵。

<a id="s4-4"></a>

### 4.4 叉乘矩阵

定义：

$$
[a]_\times=
\begin{bmatrix}
0&-a_z&a_y\\
a_z&0&-a_x\\
-a_y&a_x&0
\end{bmatrix}
$$

满足 $[a]_\times b=a\times b$，并且 $a\times b=-b\times a$。后面推导中的负号经常来自这个反交换关系。

<a id="s4-5"></a>

### 4.5 方差与标准差

标准差描述误差的典型尺度，方差是标准差的平方。若位置标准差是 0.1 m：

$$
\sigma=0.1\ \mathrm m,\qquad \sigma^2=0.01\ \mathrm{m}^2
$$

协方差矩阵对角线上放方差，不直接放标准差。因此 0.01 的方差对应 0.1 m 的标准差，而不是 0.01 m。

<a id="s4-6"></a>

### 4.6 协方差的每个元素

对零均值位置误差 $\delta s=(\delta x,\delta y,\delta z)^T$：

$$
\Sigma=\mathbb E[\delta s\delta s^T]=
\begin{bmatrix}
\mathbb E[\delta x^2]&\mathbb E[\delta x\delta y]&\mathbb E[\delta x\delta z]\\
\mathbb E[\delta y\delta x]&\mathbb E[\delta y^2]&\mathbb E[\delta y\delta z]\\
\mathbb E[\delta z\delta x]&\mathbb E[\delta z\delta y]&\mathbb E[\delta z^2]
\end{bmatrix}
$$

对角线是各方向方差，非对角线描述误差一起变化的相关性。这里 $\mathbb E$ 表示期望，与后文用字母 $E$ 简写的旋转矩阵不是同一个符号。

各块可能有不同单位。例如位置方差用 m²，速度方差用 (m/s)²，位置与速度的互协方差用 m²/s。不能直接比较不同物理量的数值大小来判断谁“更准”。

<a id="s4-7"></a>

### 4.7 一个点也可以有测量协方差

单个点无法凭自身估计一组样本的统计分布，但可以根据传感器已知或假设的测距、测角噪声，传播得到它的位置不确定性。本文的 $\Sigma_L$ 就是这种测量噪声模型的结果。

地图体素内多个点的空间分布协方差则来自历史点统计。它与单点测量协方差不同，后面的 NDT 会同时用到两者。

<a id="s5"></a>

## 5 坐标系与真正的点到面距离

<a id="s5-1"></a>

### 5.1 三种点坐标

| 记号 | 含义 | 对应代码 |
| --- | --- | --- |
| L | 雷达坐标系 | 原始雷达点 |
| I | IMU 或机体坐标系 | `cloud_body` |
| W | 初始化建立的世界坐标系 | `camera_init` |
| s | 雷达系点 | `pt_lidar` |
| b | IMU 系点 | `gs_body.pt` |
| y | 世界系点 | `gs_world.pt` |

固定外参为 $R_e,t_{IL}$，运动位姿为 $R,p$：

$$
b=R_es+t_{IL},\qquad y=Rb+p
$$

注意：$s,b,y$ 是某个环境点的位置；$p$ 是 IMU 原点的位置。传感器移动时，环境点在不同坐标系中的坐标会变化，但环境点本身可以是静止的。

<a id="s5-2"></a>

### 5.2 用平面法向和中心定义一个面

平面由单位法向 $n$ 和面上一点 $q$ 表示：

$$
n^T(y-q)=0,\qquad \|n\|=1
$$

$q$ 常取拟合平面的点均值。它是平面上的参考位置，不要求是当前激光点的垂足。

<a id="s5-3"></a>

### 5.3 一般倾斜平面的距离

当前世界点 $y$ 到平面的有符号距离：

$$
e_P=n^T(y-q)
=n_x(y_x-q_x)+n_y(y_y-q_y)+n_z(y_z-q_z)
$$

几何距离为 $|e_P|$，单位米。若使用未归一化法向，必须再除以法向长度。代码拟合后对法向作归一化，因此可以直接使用点积。

<a id="s5-4"></a>

### 5.4 为什么旧例子只减 x 或 y

若平面方程是 $x=2.14$，它的单位法向可以取 $(1,0,0)^T$，公式自然变成 $e_P=y_x-2.14$。这仍然是在计算垂直距离，只是特殊法向使其他两个系数为零。

一般倾斜平面三个法向分量均非零，就必须组合 xyz 差值。本手册的 A 平面取：

$$
n_A=\frac13(1,2,2)^T,\qquad y_A-q_A=(0.02,-0.03,-0.04)^T
$$

于是：

$$
e_A=\frac13(0.02)+\frac23(-0.03)+\frac23(-0.04)=-0.04\ \mathrm m
$$

<a id="s5-5"></a>

### 5.5 距离平面中心与距离平面不一样

该点到中心的距离为：

$$
\|y_A-q_A\|=\sqrt{0.02^2+0.03^2+0.04^2}\approx0.053852\ \mathrm m
$$

点到面距离是 0.04 m。垂足为：

$$
f=y-e_Pn
$$

它满足 $n^T(f-q)=0$，且 $y-f$ 与法向平行。图中的红线是垂距，灰色虚线是点到中心的连线。

![两个倾斜平面的垂距及观测矩阵](fig/three_point_inclined_planes.png)

<a id="s5-6"></a>

### 5.6 同一个平面为什么能影响六个运动分量

平面约束的输出只有一个距离，但改变任意一个旋转或平移分量，都可能改变点的世界位置，从而改变这个距离。一个标量函数可以依赖多个输入，求导后是一行含多个非零系数的雅可比。

“一条约束”表示只有一个标量要求，不表示只允许机器人沿一个坐标轴运动。后文的两行倾斜平面雅可比，各有六个非零系数。

<a id="s6"></a>

## 6 分清时间增量估计误差和滤波修正

<a id="s6-1"></a>

### 6.1 四种量先放在一起比较

| 量 | 定义 | 回答的问题 |
| --- | --- | --- |
| 状态估计 v | 滤波器当前保存的速度 | 现在估计运动得多快 |
| 时间增量 Δv | 下一时刻速度减当前速度 | 这段时间速度改变多少 |
| 估计误差 δv | 同一时刻真实速度减估计速度 | 现在估计错了多少 |
| 修正量 δv 的估计 | 卡尔曼更新根据观测求出的误差估计 | 现在应把保存的速度校正多少 |

误差状态滤波器用 $\delta$ 表示局部估计误差，而运动随时间的差分常用 $\Delta$。代码中更新向量也常叫 `delta_x`，它是根据数据估计出的误差修正，不等于真实未知误差本身。

<a id="s6-2"></a>

### 6.2 为什么误差也有一条速度传播公式

先用 $A$ 代表世界系运动加速度。估计与真实状态在同样的一阶积分模型下分别满足：

$$
v_{\mathrm{est,new}}=v_{\mathrm{est}}+A_{\mathrm{est}}\Delta t
$$

$$
v_{\mathrm{true,new}}\approx v_{\mathrm{true}}+A_{\mathrm{true}}\Delta t
$$

两式相减，并定义 $\delta v=v_{\mathrm{true}}-v_{\mathrm{est}}$、$\delta A=A_{\mathrm{true}}-A_{\mathrm{est}}$：

$$
\delta v_{\mathrm{new}}\approx\delta v+\delta A\Delta t
$$

它是“真实预测减估计预测”推导出的误差传播式，没有把速度随时间的增量直接当作速度使用。

<a id="s6-3"></a>

### 6.3 一组可以直接验算的数字

当前估计速度为 3.0 m/s，真实速度为 3.2 m/s；估计加速度为 1.0 m/s²，真实加速度为 1.1 m/s²；时间为 0.1 s：

$$
v_{\mathrm{est,new}}=3.0+1.0(0.1)=3.10\ \mathrm{m/s}
$$

$$
v_{\mathrm{true,new}}=3.2+1.1(0.1)=3.31\ \mathrm{m/s}
$$

因此新误差为 0.21 m/s，也可以直接从旧误差传播：

$$
\delta v_{\mathrm{new}}=0.2+(1.1-1.0)(0.1)=0.21\ \mathrm{m/s}
$$

但估计速度的时间增量是 $3.10-3.0=0.10$ m/s。0.10 和 0.21 分别回答两个问题。

![速度随时间的增量与同一时刻的估计误差](fig/learning_velocity_error.png)

<a id="s6-4"></a>

### 6.4 滤波更新又怎样使用误差

真实误差不可直接知道。观测更新计算它的估计 $\widehat{\delta x}$，再加入名义状态。例如：

$$
v^+=v^-+\widehat{\delta v}
$$

推导 F 时讨论的是未知误差如何传播；求 K 和 z 时讨论怎样估计该误差；`State::plus()` 则把估计出的修正量写回状态。三个环节需要前后衔接。

**自测：**如果更新求得 $\widehat{\delta p}=0.01$ m，能否直接认定整帧位移为 0.01 m？应回答：还需要考虑预测及本帧其他更新，整帧位移取最终位置差。

<a id="s7"></a>

## 7 为什么误差状态分成八个三维块

<a id="s7-1"></a>

### 7.1 名义状态和误差状态

名义状态是程序保存的当前估计：

$$
x=(R,p,v,b_a,b_\omega,g,a,\omega)
$$

它并不是可以直接用普通加法处理的 24 个标量：旋转 $R$ 属于 SO(3)，由 3×3 矩阵保存，但只有三个旋转自由度。误差状态则在当前估计附近使用三维小旋转：

$$
\delta x=
\begin{bmatrix}
\delta\theta^T&\delta p^T&\delta v^T&
\delta b_a^T&\delta b_\omega^T&\delta g^T&
\delta a^T&\delta\omega^T
\end{bmatrix}^T\in\mathbb R^{24}
$$

八组各三维，共 24 维。这里的排列是矩阵分块、代码下标和 JSON 误差向量的共同依据。

<a id="s7-2"></a>

### 7.2 八组与代码的准确对应

| 组号 | 误差 | 名义状态字段 | C++ 起始下标 | 单位 |
| --- | --- | --- | --- | --- |
| 1 | $\delta\theta$ | `rot_` 或示例 `rot` | 0 | rad |
| 2 | $\delta p$ | `pos_` / `pos` | 3 | m |
| 3 | $\delta v$ | `vel_` / `vel` | 6 | m/s |
| 4 | $\delta b_a$ | `ba_` / `ba` | 9 | m/s² |
| 5 | $\delta b_\omega$ | `bw_` / `bw` | 12 | rad/s |
| 6 | $\delta g$ | `grav_` / `grav` | 15 | m/s² |
| 7 | $\delta a$ | `imu_a_` / `imu_a` | 18 | m/s² |
| 8 | $\delta\omega$ | `imu_w_` / `imu_w` | 21 | rad/s |

例如位置是下标 3、4、5；写成 `segment<3>(3)`。速度是 6、7、8；写成 `segment<3>(6)`。全部下标从零开始。

对应源码：[State.h](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/State.h)、[State::operator+=](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/State.cc#L32)，独立例子为 [State](examples/inclined_planes_numeric.cpp#L85)。

<a id="s7-3"></a>

### 7.3 为什么还要同时估计比力角速度与偏置

IMU 原始读数的模型是：

$$
\widetilde a_m=a+b_a+\nu_a,\qquad
\omega_m=\omega+b_\omega+\nu_\omega
$$

$a,\omega$ 描述运动相关的比力和角速度，$b_a,b_\omega$ 描述传感器系统性偏置。即使机器人不动，传感器也可能有偏置；即使偏置不变，真实运动也会改变比力和角速度。它们是不同未知量，因此各有状态块。

当前项目用状态中的 $a,\omega$ 进行预测，再用原始 IMU 作为观测去修正“运动量加偏置”。不能把这个模型直接替换成一个固定维数的其他 ESKF 模型，然后仍沿用本项目矩阵下标。

<a id="s7-4"></a>

### 7.4 比力不是世界系运动加速度

世界系运动加速度为：

$$
A_W=Ra+g
$$

静止时也可能有 $\|a\|\approx9.81$ m/s²，因为加速度计测量的比力抵消重力，满足 $Ra+g\approx0$。若把静止读数再次当作世界运动加速度直接积分，位置就会错误漂移。

<a id="s7-5"></a>

### 7.5 状态修正的注入

代码对位置、速度、偏置等使用加法，对旋转使用右乘：

$$
R^+=R^-\operatorname{Exp}(\widehat{\delta\theta}),\quad
p^+=p^-+\widehat{\delta p},\quad
v^+=v^-+\widehat{\delta v}
$$

记为 $x^+=x^-\boxplus\widehat{\delta x}$。$\widehat{\delta\theta}$ 是旋转向量，不是三个可以直接加到欧拉角上的角度分量。

<a id="s8"></a>

## 8 P 的八个对角块和示例初值

<a id="s8-1"></a>

### 8.1 完整 P 有多少块

状态协方差定义为：

$$
P=\mathbb E[\delta x\delta x^T]\in\mathbb R^{24\times24}
$$

按八组三维状态划分，它实际上有 8×8 个 3×3 小块，共 64 个块。其中八个对角块描述各状态自身的误差，其他块描述两组状态之间的互协方差。

例如 $P_{pp}$ 是位置协方差，$P_{pv}$ 是位置与速度的互协方差。协方差矩阵对称，所以 $P_{vp}=P_{pv}^T$。F 则是传播导数，不要求对称。

<a id="s8-2"></a>

### 8.2 示例为什么使用这八组数字

完整 C++ 案例假设上一帧的初始协方差为：

$$
P_0=\operatorname{diag}
\left(
0.0004I_3,\ 0.01I_3,\ 0.01I_3,\
10^{-6}I_3,\ 10^{-6}I_3,\ 0.0001I_3,\
0.01I_3,\ 0.0004I_3
\right)
$$

它们依次对应上节的八组状态。该设置假设各组、各轴起初没有互相关性，且一组内三个轴的方差相同。这个简化便于演算，不是声称真实传感器误差总是各向同性且独立。

| 状态块 | 示例每轴方差 | 对应标准差 |
| --- | --- | --- |
| 旋转 | 0.0004 rad² | 0.02 rad，约 1.15° |
| 位置 | 0.01 m² | 0.1 m |
| 速度 | 0.01 (m/s)² | 0.1 m/s |
| 加速度偏置 | $10^{-6}$ (m/s²)² | 0.001 m/s² |
| 陀螺偏置 | $10^{-6}$ (rad/s)² | 0.001 rad/s |
| 重力 | 0.0001 (m/s²)² | 0.01 m/s² |
| 比力 | 0.01 (m/s²)² | 0.1 m/s² |
| 角速度 | 0.0004 (rad/s)² | 0.02 rad/s |

<a id="s8-3"></a>

### 8.3 一个数乘单位阵是什么

以位置块为例：

$$
0.01I_3=
\begin{bmatrix}
0.01&0&0\\
0&0.01&0\\
0&0&0.01
\end{bmatrix}
$$

三个对角元素分别是 xyz 方差。它们不是位置坐标，也不是三轴速度。后续预测会通过 F 建立相关性，因此 P 通常不再是对角阵。

<a id="s8-4"></a>

### 8.4 示例初值与真实节点初始化的区别

示例的 $P_0$ 是教学输入。实际 [KILO::process 初始化分支](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L1077) 将首帧状态协方差赋为：

$$
P_{\mathrm{init}}=10^{-6}I_{24}
$$

真实运行到后续帧时，P 已经过许多次预测和观测更新，来自上一时刻的后验。当前三个雷达点不会反过来决定“上一帧初始协方差应是这八个数字”。

<a id="s9"></a>

## 9 运动预测初始化与 IMU 观测

<a id="s9-1"></a>

### 9.1 从运动方程得到状态预测

对当前比力、角速度和状态，连续形式为：

$$
\dot R=R[\omega]_\times,\qquad
\dot p=v,\qquad
\dot v=Ra+g
$$

在一个小时间步内，当前代码采用：

$$
R^-=R\operatorname{Exp}(\omega\Delta t),\qquad
p^-=p+v\Delta t,\qquad
v^-=v+(Ra+g)\Delta t
$$

对应 [getFunctionfInertial](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/eskf.cc#L37)。计算增量时使用旧状态，之后一起注入；位置本步没有额外的 $\frac12(Ra+g)\Delta t^2$ 项。

<a id="s9-2"></a>

### 9.2 Exp 怎样把小旋转向量变成旋转矩阵

对旋转向量 $\phi$，令 $\theta=\|\phi\|$，Rodrigues 公式为：

$$
\operatorname{Exp}(\phi)=I_3+
\frac{\sin\theta}{\theta}[\phi]_\times+
\frac{1-\cos\theta}{\theta^2}[\phi]_\times^2
$$

它输出 3×3 旋转矩阵。$\phi=0$ 时取极限 $I_3$，小角度时可近似为 $I_3+[\phi]_\times$。这里的 Exp 是旋转指数映射，不是把矩阵的九个元素分别求普通指数。

示例 [expSO3](examples/inclined_planes_numeric.cpp) 实现这条公式；生产代码使用 `common/math_utils.hpp` 中的 `Exp`。

<a id="s9-3"></a>

### 9.3 为什么开始时需要静止

静止时，角速度读数均值主要反映陀螺偏置，加速度计均值反映重力的反方向。设初始化包有 N 个 IMU 样本：

$$
\bar a=\frac1N\sum_j a_j^{\mathrm{raw}},\qquad
\bar\omega=\frac1N\sum_j\omega_j^{\mathrm{raw}}
$$

代码令 $b_{\omega,0}=\bar\omega$，并记 $a_{\mathrm{norm}}=\|\bar a\|$。重力对齐模式选择：

$$
g_0=(0,0,-g_c)^T,\qquad
R_0\left(-\frac{\bar a}{\|\bar a\|}\right)=(0,0,-1)^T
$$

$g_c$ 是配置中的重力常数。负号来自静止比力与重力相反。静态重力方向能约束倾斜，不能确定绝对航向。

对应 [state_initial.hpp](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/preprocess/state_initial.hpp)。当前 `process()` 对首个有效包 `ingest()` 一次就使用初始化值，没有在该调用处等待多帧静止窗口或用 `isReady()` 控制累积。

<a id="s9-4"></a>

### 9.4 原始 IMU 如何变成观测创新

原始加速度先做尺度归一化：

$$
\widetilde a_m=\frac{g_c}{a_{\mathrm{norm}}}a_m^{\mathrm{raw}}
$$

然后组装六维创新：

$$
z_{\mathrm{imu}}=
\begin{bmatrix}
\widetilde a_m-a-b_a\\
\omega_m-\omega-b_\omega
\end{bmatrix}
$$

观测模型是 $h_{\mathrm{imu}}(x)=(a+b_a,\omega+b_\omega)^T$，因此它对偏置块和 $a,\omega$ 块的导数都是单位阵。代码的稀疏观测结构为：

$$
H_{\mathrm{imu}}[:,9{:}15]=I_6,\qquad
H_{\mathrm{imu}}[:,18{:}24]=I_6
$$

这里使用从零开始、左闭右开的区间，其余列为零。执行先预测到 IMU 时间，再按标准增益计算修正。见 [predictUpdateImu](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L885) 和 [updateByImu](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/eskf.cc#L290)。

<a id="s9-5"></a>

### 9.5 这些噪声配置是否需要再平方

`imu_acc_meas_noise` 和 `imu_gyr_meas_noise` 在本实现中直接填入观测协方差对角线，不在读取后再平方。相反，`dept_err`、`beam_err` 作为标准差，在单点噪声模型中会先平方。

看到参数名含 noise 时，不能统一按标准差处理，应检查其真实赋值位置。

<a id="s10"></a>

## 10 完整 F 矩阵与每一块的推导

<a id="s10-1"></a>

### 10.1 F 作用于误差而不是直接乘名义状态

F 是离散误差状态转移雅可比：

$$
\delta x_{\mathrm{new}}\approx F\delta x+\text{过程噪声}
$$

它描述“旧误差怎样变成新误差”。名义状态的预测仍使用上一节的运动方程和旋转乘法，不能把保存着旋转矩阵的名义状态直接当一个 24 维欧氏向量用 F 相乘。

<a id="s10-2"></a>

### 10.2 完整的八行八列分块形式

行、列均按 $\theta,p,v,b_a,b_\omega,g,a,\omega$ 排列。令 $E=\operatorname{Exp}(-\omega\Delta t)$，每个零都是 3×3 零矩阵：

$$
F=
\begin{bmatrix}
E&0&0&0&0&0&0&\Delta t I_3\\
0&I_3&\Delta t I_3&0&0&0&0&0\\
-\Delta t R[a]_\times&0&I_3&0&0&\Delta t I_3&\Delta t R&0\\
0&0&0&I_3&0&0&0&0\\
0&0&0&0&I_3&0&0&0\\
0&0&0&0&0&I_3&0&0\\
0&0&0&0&0&0&I_3&0\\
0&0&0&0&0&0&0&I_3
\end{bmatrix}\in\mathbb R^{24\times24}
$$

该矩阵不要求对称。速度误差会影响位置预测，但位置误差不进入当前这一步速度预测，所以 $F_{pv}$ 非零而 $F_{vp}$ 为零。

<a id="s10-3"></a>

### 10.3 如何由下标定位八个块

第一个下标表示新误差所在行，第二个下标表示旧误差所在列：

| 块 | 第几组行列 | C++ 起始位置 | 影响关系 |
| --- | --- | --- | --- |
| $F_{\theta\theta}$ | 1 行组、1 列组 | `(0,0)` | 原有旋转误差的表达改变 |
| $F_{\theta\omega}$ | 1 行组、8 列组 | `(0,21)` | 角速度误差积累为旋转误差 |
| $F_{pv}$ | 2 行组、3 列组 | `(3,6)` | 速度误差积累为位置误差 |
| $F_{v\theta}$ | 3 行组、1 列组 | `(6,0)` | 姿态不准使比力投错方向 |
| $F_{vg}$ | 3 行组、6 列组 | `(6,15)` | 重力误差进入速度 |
| $F_{va}$ | 3 行组、7 列组 | `(6,18)` | 比力误差进入速度 |

例如 `block<3,3>(3,6)` 是位置行、速度列，不是“第三个状态到第六个状态”。3、6 是展平后从零开始的元素下标。

<a id="s10-4"></a>

### 10.4 位置行的推导

从真实与估计的位置积分式相减：

$$
\delta p_{\mathrm{new}}
=(p+\delta p)+(v+\delta v)\Delta t-(p+v\Delta t)
=\delta p+\Delta t\delta v
$$

所以 $F_{pp}=I_3$、$F_{pv}=\Delta t I_3$。若旧位置误差为零、旧速度误差为 $(0.2,0,0)$ m/s，时间 0.1 s，则新增位置误差为 $(0.02,0,0)$ m。

<a id="s10-5"></a>

### 10.5 速度行的完整一阶展开

使用右扰动定义：

$$
R_{\mathrm{true}}=R\operatorname{Exp}(\delta\theta),\qquad
a_{\mathrm{true}}=a+\delta a
$$

对比力变换作一阶展开：

$$
\begin{aligned}
R_{\mathrm{true}}a_{\mathrm{true}}
&\approx R(I_3+[\delta\theta]_\times)(a+\delta a)\\
&\approx Ra+R[\delta\theta]_\times a+R\delta a\\
&=Ra-R[a]_\times\delta\theta+R\delta a.
\end{aligned}
$$

忽略的是两个小误差相乘的高阶项。再加上重力误差并积分：

$$
\delta v_{\mathrm{new}}
\approx\delta v-\Delta t R[a]_\times\delta\theta
+\Delta t\delta g+\Delta t R\delta a
$$

这就得到速度行中的四个非零块。$-\Delta t R[a]_\times$ 的负号来自 $\delta\theta\times a=-a\times\delta\theta$。

<a id="s10-6"></a>

### 10.6 第零个块为什么是 E

第零个块指左上角的 3×3 旋转误差块。右扰动的 $\delta\theta$ 用当前机体系表达，机体转动后，误差在新坐标轴上的分量会变化。

先令 $\delta\omega=0$，只观察已有误差。定义本次名义旋转 $\Omega=\operatorname{Exp}(\omega\Delta t)$。有：

$$
R_{\mathrm{new}}=R\Omega,\qquad
R_{\mathrm{true,new}}=R\operatorname{Exp}(\delta\theta)\Omega
$$

按新时刻的右误差定义：

$$
R_{\mathrm{true,new}}=R\Omega\operatorname{Exp}(\delta\theta_{\mathrm{new}})
$$

两式相等，左乘逆矩阵后得到：

$$
\operatorname{Exp}(\delta\theta_{\mathrm{new}})
=\Omega^T\operatorname{Exp}(\delta\theta)\Omega
=\operatorname{Exp}(\Omega^T\delta\theta)
$$

对小旋转误差，于是：

$$
\delta\theta_{\mathrm{new}}
\approx\Omega^T\delta\theta
=\operatorname{Exp}(-\omega\Delta t)\delta\theta
$$

负号来自坐标系变换的逆：机体轴正向转动，原有误差的坐标分量按反方向变换。E 是这个矩阵的简写，不是固定的单位阵。

<a id="s10-7"></a>

### 10.7 一个只改变误差表达方向的例子

若旧误差为 $(0.01,0,0)^T$ rad，机体绕 z 正向转 90°，在同角速度、无新增角速度误差的条件下：

$$
E=R_z(-90^\circ)=
\begin{bmatrix}0&1&0\\-1&0&0\\0&0&1\end{bmatrix}
$$

$$
\delta\theta_{\mathrm{new}}=E\delta\theta=(0,-0.01,0)^T\ \mathrm{rad}
$$

同一个误差的大小没变，只是旧 x 方向改用新机体系表示时成了负 y 方向。若 $\omega=0$，则 $E=\operatorname{Exp}(0)=I_3$。

![同一个小旋转误差在新旧机体系中的表达](fig/learning_rotation_frame.png)

<a id="s10-8"></a>

### 10.8 角速度误差怎样进入旋转

右扰动误差的连续形式为：

$$
\delta\dot\theta\approx-[\omega]_\times\delta\theta+\delta\omega
$$

当前代码保留自身传播的旋转指数，使用小步长近似将角速度误差积累写为：

$$
\delta\theta_{\mathrm{new}}\approx
\operatorname{Exp}(-\omega\Delta t)\delta\theta+\Delta t\delta\omega
$$

因此 $F_{\theta\omega}=\Delta tI_3$。它是代码采用的离散近似；若进一步保留完整离散化，还会涉及 SO(3) 右雅可比，不能把当前矩阵称为对所有时间步都精确的离散解。

<a id="s10-9"></a>

### 10.9 剩余五行为什么是单位块

预测阶段的偏置、重力、比力和角速度名义值保持当前值，因此它们的旧误差在确定性模型下保留到新时刻，对角导数为单位阵。

这不等于真实运动一定不变：预测期间未建模的变化通过过程噪声增长体现，之后 IMU 与激光观测还会修正状态。

<a id="s10-10"></a>

### 10.10 两个常见的零块疑问

为什么没有直接的 $F_{v,b_a}$、$F_{\theta,b_\omega}$？因为此项目预测使用的是已估计的 $a,\omega$ 状态，原始读数与偏置的关系在 IMU 观测更新中处理。

为什么位置行没有姿态、比力、重力块？因为代码采用 $p^-=p+v\Delta t$，没有在这个积分步写入半加速度项。姿态、比力、重力误差先进入速度，再通过后续传播影响位置。

<a id="s10-11"></a>

### 10.11 对照实际六处赋值

对应 [getFxInertial](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/eskf.cc#L84)：

```cpp
StateF Fx = StateF::Identity();
Fx.block<3, 3>(0, 0) = Exp(Eigen::Vector3d(-dt * input.imu_gyr));
Fx.block<3, 3>(0, 21) = dt * Mat3D::Identity();
Fx.block<3, 3>(3, 6) = dt * Mat3D::Identity();
Fx.block<3, 3>(6, 0) = -dt * state_.rot_ * SKEW_SYM_MATRIX(input.imu_acc);
Fx.block<3, 3>(6, 15) = dt * Mat3D::Identity();
Fx.block<3, 3>(6, 18) = dt * state_.rot_;
```

初始化单位阵已给出八个对角块，后面只是替换一个对角块并填写五个耦合块。

<a id="s11"></a>

## 11 Q 的含义和速度参数为什么取 20

<a id="s11-1"></a>

### 11.1 把 P F Q 放在同一条公式中理解

代码实际使用：

$$
P^-=FPF^T+\Delta t^2Q
$$

| 符号 | 负责什么 |
| --- | --- |
| P | 当前估计误差的大小与相关性 |
| F | 原有误差如何传播和耦合 |
| Q | 本次预测额外引入的不确定性系数 |
| $\Delta t^2Q$ | 当前实现真正加到协方差上的过程噪声项 |

Q 改变估计的不确定性，不直接把名义速度改成某个数。

<a id="s11-2"></a>

### 11.2 完整八块排列

在惯性模型下：

$$
Q=\operatorname{diag}
\left(
0_3,\ 0_3,\ q_vI_3,\ q_{ba}I_3,\ q_{b\omega}I_3,\
0_3,\ q_aI_3,\ q_\omega I_3
\right)
$$

其中 $0_3$ 表示 3×3 零矩阵。默认读取值为：

| 状态块 | 配置键 | 默认系数 |
| --- | --- | --- |
| 速度 | `vel_process_cov` | 20 |
| 加速度偏置 | `acc_bias_process_cov` | 0.001 |
| 陀螺偏置 | `gyr_bias_process_cov` | 0.001 |
| 比力 | `imu_acc_process_cov` | 500 |
| 角速度 | `imu_gyr_process_cov` | 1000 |

旋转、位置、重力没有直接过程噪声块，但它们仍会通过 F 传播相关状态的不确定性。

<a id="s11-3"></a>

### 11.3 20 的来源

[KILO::initializeFromYaml](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L291) 读取：

```cpp
const double vel_process_cov =
    yaml_helper.get<double>("vel_process_cov", 20.0);
```

若 YAML 未配置该键，就使用 20；配置了就使用配置值。20 是实现者设置的可调默认参数，这段代码没有通过当前雷达点、当前速度或某个标定公式推导它，也没有给出其对所有场景最优的证明。

<a id="s11-4"></a>

### 11.4 实际增加了多少速度方差

速度块为 $Q_{vv}=20I_3$，所以单次直接增加：

$$
\Delta P_{vv}^{Q}=20\Delta t^2I_3
$$

| 时间步 | 每轴直接新增速度方差 |
| --- | --- |
| 0.1 s | 0.2 (m/s)² |
| 0.01 s | 0.002 (m/s)² |
| 0.001 s | 0.00002 (m/s)² |

例如，假设 $FPF^T$ 算出的某轴速度方差为 0.01，在 0.1 s 的这次预测中加入 0.2 后变成 0.21，对应标准差约 0.458 m/s。这不是说当前速度变成了 0.458 或 20 m/s。

较大的 $q_v$ 让速度预测不确定性增长更快，并通过后续传播影响位姿滤波。具体观测修正多大，还取决于 H、V 和完整互协方差，不能只看一个 Q 数字。

<a id="s11-5"></a>

### 11.5 为什么不能把 Q 随意当成连续噪声谱密度

当前代码明确乘 $\Delta t^2$。若从严格连续时间白噪声模型开始，一般应通过下式离散化：

$$
Q_d=\int_0^{\Delta t}\Phi(\tau)GQ_cG^T\Phi(\tau)^T\,d\tau
$$

当前实现没有执行这个积分。学习本项目时应按实际的参数化过程噪声系数理解 Q，不能把它直接当作具有另一套单位的连续谱密度后原样代入。

**动手检查：**只修改示例中 Q 的速度系数，观察本次预测的名义位置、速度是否直接变化，再观察 P 的速度块。应看到变化首先发生在协方差中。

<a id="s12"></a>

## 12 从测距测角误差推导单点协方差

<a id="s12-1"></a>

### 12.1 先读懂两个协方差分别是什么

截图中逗号左右的两条公式分别是：

$$
\Sigma_L=\sigma_d^2uu^T+d^2\sigma_\alpha^2(I_3-uu^T),
\qquad
\Sigma_I=R_e\Sigma_LR_e^T
$$

第一条构造一个点在雷达系中的测量协方差；第二条将同一份误差转换到 IMU 系表达。两个都是 3×3 矩阵，第二条没有新增一次传感器测量。

这里 $I_3$ 是单位矩阵，而 $\Sigma_I$ 的下标 I 表示 IMU 坐标系。原文截图中字母相近时，要先分清它们的位置。

<a id="s12-2"></a>

### 12.2 距离方向与两个切向方向

对一个雷达点 $s$：

$$
d=\|s\|,\qquad u=\frac{s}{d},\qquad s=du
$$

$u$ 是单位视线方向。再任取两个互相正交、也与 u 正交的单位方向 $t_1,t_2$。它们与 u 构成三维正交基。

测距误差 $\varepsilon_d$ 只沿 u 改变点位置。两个小测角误差分别让点向两个切向偏移，小角度下位置偏移尺度约为距离乘角度：

$$
\delta s\approx u\varepsilon_d
+d\,t_1\varepsilon_{\alpha1}
+d\,t_2\varepsilon_{\alpha2}
$$

这里 $d\,t_1$ 是距离乘方向，不是时间间隔。将它们显式分开写，是为了避免与 $\Delta t$ 混淆。

<a id="s12-3"></a>

### 12.3 测距项为什么是一个外积

令 $\mathbb E[\varepsilon_d]=0$、$\mathbb E[\varepsilon_d^2]=\sigma_d^2$：

$$
\Sigma_{\mathrm{range}}
=\mathbb E[(u\varepsilon_d)(u\varepsilon_d)^T]
=\sigma_d^2uu^T
$$

展开时，$\delta x=u_x\varepsilon_d$、$\delta y=u_y\varepsilon_d$，所以 xy 协方差为 $u_xu_y\sigma_d^2$。同一次距离误差会同时改变 xyz 分量，因此这个 3×3 矩阵一般不是对角阵。

<a id="s12-4"></a>

### 12.4 测角项为什么带距离平方

小角度的横向位置误差近似为 $d\varepsilon_\alpha$，因此标准差约为 $d\sigma_\alpha$，方差约为 $d^2\sigma_\alpha^2$。

若两个切向角误差相互独立、标准差相同：

$$
\Sigma_{\mathrm{angle}}
=d^2\sigma_\alpha^2
(t_1t_1^T+t_2t_2^T)
$$

正交基满足：

$$
uu^T+t_1t_1^T+t_2t_2^T=I_3
$$

所以：

$$
\Sigma_{\mathrm{angle}}
=d^2\sigma_\alpha^2(I_3-uu^T)
$$

这一步解释了两个结构：距离越远，横向误差越大；$I_3-uu^T$ 只保留垂直射线的方向。

<a id="s12-5"></a>

### 12.5 两项为什么可以相加

假设测距与两个切向测角误差零均值且相互独立，位置误差协方差展开中的交叉项为零，于是：

$$
\Sigma_L=\Sigma_{\mathrm{range}}+\Sigma_{\mathrm{angle}}
$$

它采用两个切向角误差强度相同的局部噪声模型，不能自动代表任意非均匀、相关或复杂角度误差模型。

![测距和测角误差的方向以及按 A 点参数计算的误差截面](fig/learning_point_noise.png)

左图是几何示意，为看清方向放大了角度与偏移；右图按 A 点参数绘制误差截面。图示比例放大不改变下面的数值计算。

<a id="s12-6"></a>

### 12.6 A 点的逐项数值计算

取原始点 $s_A=(2,1,0.5)^T$ m：

$$
d=\sqrt{5.25}=2.291287847\ \mathrm m,\qquad
u=
\begin{bmatrix}0.872871561\\0.436435780\\0.218217890\end{bmatrix}
$$

当前示例采用配置对应的标准差：

$$
\sigma_d=0.04\ \mathrm m,\qquad
\sigma_\alpha=0.1\frac{\pi}{180}=0.001745329252\ \mathrm{rad}
$$

得到：

$$
\sigma_d^2=0.0016,\qquad
d^2\sigma_\alpha^2=0.00001599241454
$$

$$
uu^T=
\begin{bmatrix}
0.761904762&0.380952381&0.190476190\\
0.380952381&0.190476190&0.095238095\\
0.190476190&0.095238095&0.047619048
\end{bmatrix}
$$

以两个元素为例：

$$
\Sigma_{L,xx}
=0.0016(0.761904762)
+0.00001599241454(1-0.761904762)
=0.001222855337
$$

$$
\Sigma_{L,xy}
=0.0016(0.380952381)
+0.00001599241454(0-0.380952381)
=0.000603431461
$$

全部计算后：

$$
\Sigma_{L,A}=
\begin{bmatrix}
0.001222855337&0.000603431461&0.000301715731\\
0.000603431461&0.000317708145&0.000150857865\\
0.000301715731&0.000150857865&0.000091421347
\end{bmatrix}\ \mathrm{m}^2
$$

沿视线的标准差是 40 mm；任一切向约为 $d\sigma_\alpha=3.999$ mm。矩阵对角线是原始 xyz 轴上的方差，所以不会都等于这两个主方向方差。

<a id="s12-7"></a>

### 12.7 转到 IMU 系为什么是左右各乘一次旋转

点的变换为 $b=R_es+t_{IL}$。在外参固定时，真实与测量点相减后：

$$
\delta b=R_e\delta s
$$

所以：

$$
\Sigma_I
=\mathbb E[\delta b\delta b^T]
=R_e\mathbb E[\delta s\delta s^T]R_e^T
=R_e\Sigma_LR_e^T
$$

平移在误差相减时抵消。当前实现没有把外参本身的不确定性再加入这个公式。

使用贯穿例子的外参旋转，A 点变成：

$$
\Sigma_{I,A}=
\begin{bmatrix}
0.001135362015&0.000635441053&0.000341051761\\
0.000635441053&0.000376718069&0.000193607447\\
0.000341051761&0.000193607447&0.000119904745
\end{bmatrix}\ \mathrm{m}^2
$$

换坐标后，不确定性椭球的主轴也随之旋转，信息本身并没有凭空增加。若 $R_e=I_3$，则两份矩阵相同。

<a id="s12-8"></a>

### 12.8 世界点协方差还要考虑位姿误差

对 $y=Rb+p$ 作一阶扰动：

$$
\delta y=-R[b]_\times\delta\theta+R\delta b+\delta p
$$

当前 [computeWorldPointCov](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L428) 使用：

$$
\Sigma_W=
R\Sigma_IR^T+
R[b]_\times P_{\theta\theta}(R[b]_\times)^T+
P_{pp}
$$

第一项来自点测量，第二项来自姿态误差，第三项来自位置误差。后两项由 `use_state_covariance_for_lidar_points` 控制，默认启用。

完整一阶传播还会有姿态与位置互协方差项；当前函数省略了这些交叉项。这是本实现的近似，不应误读为完整 P 中根本不存在互协方差。

<a id="s12-9"></a>

### 12.9 对照两种代码写法

生产代码 [calculatePointMeasureCov](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/voxel_map_utils.hpp#L279) 显式构造径向与两个正交切向基；C++ 例子 [pointCovariance](examples/inclined_planes_numeric.cpp#L114) 使用等价的紧凑形式：

```cpp
const double distance = point.norm();
const Vec3 unit = point / distance;
const Mat3 radial = unit * unit.transpose();
const double angular_std = 0.1 * kPi / 180.;
return 0.04 * 0.04 * radial
    + distance * distance * angular_std * angular_std
        * (Mat3::Identity() - radial);
```

**自测：**距离扩大两倍、其他条件不变，横向标准差扩大两倍，横向方差扩大四倍；径向标准差在这个固定测距噪声模型中保持不变。

<a id="s13"></a>

## 13 地图平面和 NDT 参数从哪里来

<a id="s13-1"></a>

### 13.1 当前三个点并不负责拟合两张平面

地图中已经有以前多帧积累的点。每个父体素维护平面统计，必要时再维护 2×2×2 个 NDT 子体素。当前点查询这些历史特征，并生成几何约束。

因此三个当前点可以分别匹配两个历史平面和一个历史分布；这不等于“只用三个当前点拟合两张独立平面和一个稳定三维分布”。

<a id="s13-2"></a>

### 13.2 平面中心和法向的拟合

对于父体素中 N 个历史世界点 $y_j$，计算中心和几何分布协方差：

$$
q=\frac1N\sum_jy_j,\qquad
A=\frac1N\sum_jy_jy_j^T-qq^T
$$

对称化后特征分解：

$$
A=U\operatorname{diag}(\lambda_0,\lambda_1,\lambda_2)U^T,\qquad
\lambda_0\le\lambda_1\le\lambda_2
$$

最薄的方向为最小特征值对应方向，因此选 $n=U[:,0]$。平面性要求相对扁平程度与绝对厚度均满足阈值：

$$
\frac{\lambda_0}{\lambda_0+\lambda_1+\lambda_2+10^{-6}}
\le\texttt{planar\_ratio},\qquad
\lambda_0\le\texttt{planar\_thickness}^2
$$

对应 [Plane::fit](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/gaussian_voxel_map.cc#L119)。这里 A 描述历史点的空间形状，不等于单个点的测量协方差。

<a id="s13-3"></a>

### 13.3 平面参数为什么也需要不确定性

法向 n 和中心 q 都由带噪声历史点计算，因此它们也有误差。将参数按六维排列：

$$
\eta=\begin{bmatrix}n\\q\end{bmatrix},\qquad
\Sigma_{nq}=
\begin{bmatrix}
\Sigma_{nn}&\Sigma_{n,q}\\
\Sigma_{n,q}^T&\Sigma_{qq}
\end{bmatrix}\in\mathbb R^{6\times6}
$$

左上是法向协方差，右下是中心协方差，其他块描述二者相关性。真实地图的 `plane.cov_nq` 就存这份参数不确定性。

<a id="s13-4"></a>

### 13.4 你问到的 cA cB 和 gamma 是什么

贯穿教学例子假设：

$$
c_A=5\times10^{-5},\quad c_B=8\times10^{-5},\quad
\gamma_A=1,\quad\gamma_B=1.2
$$

它们用来构造已知历史平面的参数协方差：

$$
\Sigma_{nq,i}=
\begin{bmatrix}
c_i(I_3-n_in_i^T)&0\\
0&\gamma_i C_q
\end{bmatrix}
$$

基础中心协方差为：

$$
C_q=
\begin{bmatrix}
0.0009&0.0001&-0.00006\\
0.0001&0.0016&0.00008\\
-0.00006&0.00008&0.0012
\end{bmatrix}
$$

| 参数 | 控制什么 | 本例想表达的假设 |
| --- | --- | --- |
| cA、cB | 单位法向在两个切向上的方差尺度 | B 的法向比 A 更不确定 |
| gammaA、gammaB | 平面中心协方差的倍率 | B 的中心方差取基础值的 1.2 倍 |

$I_3-nn^T$ 将法向误差限制在垂直 n 的切平面，符合单位法向的一阶长度约束。c 是单位法向分量的无量纲方差尺度；gamma 是无量纲协方差倍率，不会直接改变 n 或 q 的坐标。

例如 $C_{q,xx}=0.0009$ m²，则 A 中心 x 方差为 0.0009，B 为 0.00108。方差增大 20% 对应标准差乘 $\sqrt{1.2}$，不是标准差也增大 20%。

这四个数是教学假设输入，不是程序从当前三个点求出来的结果，也不是生产前端的四个固定配置常数。真实地图由历史点计算完整 $\Sigma_{nq}$，其互协方差块不一定为零。

<a id="s13-5"></a>

### 13.5 进阶理解真实法向协方差的推导

设历史点 $y_j$ 的测量或传播协方差为 $\Sigma_j$，按各点独立作一阶近似。中心导数为 $I_3/N$。

从 $An=\lambda_0n$ 求微分，可得到：

$$
\delta n=\sum_{m=1}^{2}u_m
\frac{u_m^T(\delta A)n}{\lambda_0-\lambda_m}
$$

令 $d_j=y_j-q$，单个点的扰动引起：

$$
\delta A=\frac1N(\delta y_jd_j^T+d_j\delta y_j^T)
$$

定义：

$$
B_m=\frac{u_mn^T+nu_m^T}{N(\lambda_0-\lambda_m)},\qquad
D_j=\sum_{m=1}^{2}u_md_j^TB_m
$$

则该点对法向的作用是 $\delta n=D_j\delta y_j$，参数协方差为：

$$
\Sigma_{nq}=
\sum_j
\begin{bmatrix}D_j\\I_3/N\end{bmatrix}
\Sigma_j
\begin{bmatrix}D_j\\I_3/N\end{bmatrix}^T
$$

这里用 Bm 表示推导中间量，避免与状态转移矩阵 F 混淆。生产 [PlaneCovAccumulator](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/voxel_map_utils.hpp#L48) 通过固定大小的累积统计展开求同类一阶传播，避免保留所有历史点；特征值分母过小时对相应项作保护。

特征值间隔很小时，法向会对点扰动更加敏感，这也解释了为什么稳定的平面拟合需要足够且分布合适的历史点。

<a id="s13-6"></a>

### 13.6 NDT 子体素维护什么

每个子体素保存点数 N、均值 $\mu$、空间分布协方差 C、点噪声累加和。加入新点 y 时：

$$
\mu_{N+1}=\mu_N+\frac{y-\mu_N}{N+1}
$$

$$
C_{N+1}
=\frac{N}{N+1}C_N+
\frac{(y-\mu_N)(y-\mu_{N+1})^T}{N+1}
$$

这是稳定的增量人口协方差更新。首点还有微小对角扰动，避免数值奇异。点噪声平均值另存为：

$$
\bar\Sigma=\frac{\texttt{noise\_sum}}{N}
$$

C 表示历史点形状，$\bar\Sigma$ 表示累积点噪声的平均值；它不是把 C 除以 N 后得到的“均值协方差”。两个来源在 NDT 总协方差中分别出现。

<a id="s13-7"></a>

### 13.7 地图更新的顺序和容量

`GaussianVoxelMap::insertPoints()` 按世界点所在父体素分组，依次累积平面和子体素统计。父体素键按坐标除体素尺寸后向下取整生成。

本帧点在整帧处理结束后才插入，当前帧的桶级与整帧匹配使用此前的地图。平面拟合有最小点数、更新间隔和点数上限；地图父体素容量采用 LRU 方式限制。父体素子网格实际是 2×2×2，部分旧注释中的 3×3×3 与常量不符。

<a id="s14"></a>

## 14 从点到平面距离得到一行观测

<a id="s14-1"></a>

### 14.1 先确定几何误差的正负号

目标是当前点落到平面上，即 $e_P(x)=n^T(y-q)=0$。当前误差为负时，期望产生正向变化；误差为正时，期望产生负向变化。

未白化时，把滤波创新定义为：

$$
z_P=-e_P
$$

因为一阶展开是 $e_P(x\boxplus\delta x)\approx e_P(x)+H_P\delta x$，令新误差接近零后，得到 $H_P\delta x\approx-e_P$。

<a id="s14-2"></a>

### 14.2 为什么会出现 H 乘修正量约等于 z

以单个位置变量为例，若 $e(x)=x-10$，当前 $x=9.7$：

$$
e=-0.3,\qquad H=\frac{\partial e}{\partial x}=1,\qquad z=-e=0.3
$$

因此 $1\delta x\approx0.3$，修正后 $x+\delta x\approx10$。这里 H 是正向几何误差 e 的导数，z 是反向消除需求；不能把 H 又当作 z 的导数再额外取负。

<a id="s14-3"></a>

### 14.3 点坐标对位姿的雅可比

固定机体系点 b，应用右扰动：

$$
y(\delta\theta,\delta p)
=R\operatorname{Exp}(\delta\theta)b+p+\delta p
\approx y-R[b]_\times\delta\theta+\delta p
$$

所以：

$$
G=\frac{\partial y}{\partial(\delta\theta,\delta p)}
=\begin{bmatrix}-R[b]_\times&I_3\end{bmatrix}\in\mathbb R^{3\times6}
$$

前面三列是机体系旋转分量，后面三列是世界系平移分量。要计算的是同一个点的世界位置变化，不是先把误差绝对值取掉后再求导。

<a id="s14-4"></a>

### 14.4 沿法向组合成一行

将 $\delta y$ 沿平面法向投影：

$$
H_{P,\mathrm{raw}}=n^TG
=\begin{bmatrix}-n^TR[b]_\times&n^T\end{bmatrix}
$$

这是 1×6 的一行。六个系数分别表示某一运动分量变化一点时，该标量距离会变化多少。倾斜面通常同时依赖 xyz 平移和三轴旋转。

<a id="s14-5"></a>

### 14.5 匹配门限怎样考虑不确定性

对平面参数和当前世界点求导：

$$
J_{nq}=\begin{bmatrix}(y-q)^T&-n^T\end{bmatrix},\qquad J_y=n^T
$$

传播平面参数方差和点方差：

$$
\sigma_{\mathrm{plane}}^2=J_{nq}\Sigma_{nq}J_{nq}^T,\qquad
\sigma_{\mathrm{gate}}^2=\sigma_{\mathrm{plane}}^2+n^T\Sigma_Wn
$$

候选若不满足 $e_P^2\le9\sigma_{\mathrm{gate}}^2$ 就被舍弃。通过门限的候选按一维高斯密度评分：

$$
\operatorname{score}
=\frac1{\sqrt{2\pi\sigma_{\mathrm{gate}}^2}}
\exp\left(-\frac{e_P^2}{2\sigma_{\mathrm{gate}}^2}\right)
$$

代码在概率计算中使用微小方差下限，并选择评分最高的候选。这一步是在挑平面，尚未计算最终状态修正。

<a id="s14-6"></a>

### 14.6 最终白化使用另一份方差

当前点的状态不确定性已在 P 中参与滤波。源码最终平面观测尺度使用：

$$
v_P=\beta_P\left(
\sigma_{\mathrm{plane}}^2+n^TR\Sigma_IR^Tn
\right)+\varepsilon_P
$$

因此匹配门限中的 $\sigma_{\mathrm{gate}}^2$ 与白化用的 $v_P$ 不能直接当成同一变量。阶段设置如下：

| 阶段 | betaP | epsilonP |
| --- | --- | --- |
| 第一阶段 | 1 | 0.01 |
| 第二阶段 | 1 | 0.001 |

epsilonP 是方差下限，不是以米表示的距离阈值。

<a id="s14-7"></a>

### 14.7 白化为什么要同时除误差和雅可比

令 $\sigma_P=\sqrt{v_P}$：

$$
z_P=-\frac{e_P}{\sigma_P},\qquad
H_P=\frac{H_{P,\mathrm{raw}}}{\sigma_P}
$$

二者同时缩放，仍在表达同一个线性关系。白化后表示“误差相对噪声标准差有多大”，创新不再以米为单位；基础观测协方差变为单位量级，后续再加入鲁棒方差放大。

当前例子 A 的 $v_P=0.012625075$，$\sigma_P=0.112361361$，所以 $z_P=0.355994264$。不能把这个数直接解释为移动了 0.356 m。

<a id="s14-8"></a>

### 14.8 源码中的返回值怎样理解

在 [buildPoint2PlaneResidual](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/gaussian_voxel_map.cc#L317) 中：

```cpp
knn_res.r(0, 0) = -d * inv_std;
knn_res.J.block<1, 3>(0, 0) =
    -normalT * rot_predict * SKEW_SYM_MATRIX(p_body) * inv_std;
knn_res.J.block<1, 3>(0, 3) = normalT * inv_std;
```

`r` 字段保存创新，`J` 字段保存正向几何误差的雅可比。字段名称不应改变前面定义的符号约定。

<a id="s15"></a>

## 15 从 NDT 三维误差得到三行观测

<a id="s15-1"></a>

### 15.1 NDT 在这里约束什么

一个历史子体素给出均值 $\mu$ 和协方差信息。对当前世界点 y，几何误差为：

$$
e_N=y-\mu\in\mathbb R^3
$$

它希望当前点接近这个局部分布，并按各方向的不确定性决定误差有多严重。本实现是点到局部高斯分布的约束；不能把它当成将两帧点一一配对后取平均位移。

<a id="s15-2"></a>

### 15.2 选择有效的历史分布

源码遍历邻域父体素中的子体素，要求历史点数不少于 `ndt_min_points`，并对欧氏距离裁剪：

$$
\|e_N\|^2\le(0.5s_v)^2
$$

$s_v$ 是父体素边长，当前示例取 0.5 m，因而门限距离为 0.25 m。有效候选中选择欧氏距离最近的中心，不是按某个全局最小马氏距离选择。

<a id="s15-3"></a>

### 15.3 总协方差由三部分构成

$$
S_0=C+\bar\Sigma+R\Sigma_IR^T
$$

| 项 | 含义 |
| --- | --- |
| C | 历史子体素内点的空间分布 |
| 平均点噪声 $\bar\Sigma$ | 历史点噪声的平均贡献 |
| 当前点项 $R\Sigma_IR^T$ | 当前点在世界系的测量噪声贡献 |

最终用于白化的当前点项没有再直接加入当前 P 的位姿项；世界点的状态不确定性仍在前端其他步骤发挥作用。

<a id="s15-4"></a>

### 15.4 为什么先正则化再分解

若历史点近乎共面、共线或样本不足，S0 可能有非常小的特征值，求逆会将噪声放大。代码先对称化、加 jitter，再限制特征值和条件数。

在默认开启特征值正则化的分支，可概括为：

$$
\lambda_j'=\max\left(
\lambda_j,\varepsilon_{\mathrm{jitter}},
\varepsilon_{\mathrm{eig}},\frac{\lambda_{\max}}{\kappa_{\max}}
\right)
$$

这里条件数项对应 $\kappa_{\max}>1$ 的分支。重建矩阵后：

$$
S=\beta_N\operatorname{regularize}(S_0)+\varepsilon_NI_3
$$

本例与源码阶段设置一致，两个阶段均取 $\beta_N=10$、$\varepsilon_N=0.01$。这两个系数作用于协方差，而非直接把误差向量乘 10。

<a id="s15-5"></a>

### 15.5 Cholesky 白化怎样算

将正定 S 分解成：

$$
S=LL^T
$$

L 是下三角矩阵。白化创新和雅可比为：

$$
z_N=-L^{-1}e_N,\qquad
H_N=L^{-1}\begin{bmatrix}-R[b]_\times&I_3\end{bmatrix}
$$

不需要实际形成逆矩阵，解三角方程即可。对三个创新分量：

$$
\begin{aligned}
L_{11}z_1&=-e_1,\\
L_{21}z_1+L_{22}z_2&=-e_2,\\
L_{31}z_1+L_{32}z_2+L_{33}z_3&=-e_3.
\end{aligned}
$$

先解第一行，再代入第二、第三行。矩阵的每一列用相同 L 求解，就得到三行六列的 NDT 雅可比。

若希望从一维标准差开始理解分解的目的，见 [第 25.7 节](#s25-7)；白化后“普通平方和”的含义与完整数值见 [第 25.8 节](#s25-8)。

<a id="s15-6"></a>

### 15.6 为什么不一定能按 xyz 各除一个标准差

如果 S 有非零非对角项，三个方向的误差存在相关性，白化后一个分量可能混合原始多个坐标差。仅在对角协方差等特殊情形下，才退化为逐轴除标准差。

白化后：

$$
\|z_N\|^2=e_N^TS^{-1}e_N
$$

它是马氏距离平方，表示“相对于该分布的不确定性，这次偏差有多大”。同样的米制偏移，在方差小的方向上会受到更强约束。

<a id="s15-7"></a>

### 15.7 对照实际实现

[buildNdtResidual](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/gaussian_voxel_map.cc#L413) 先构造 $G=[-R[b]_\times,I_3]$，再使用：

```cpp
const auto Ltri = llt.matrixL();
const Eigen::Vector3d r_w = Ltri.solve(r3);
const Eigen::Matrix<double, 3, 6> H_w = Ltri.solve(H3);
knn_res.J = H_w;
knn_res.r = -r_w;
```

当前线性化把选中的分布、白化尺度视为固定，不继续对它们关于位姿的依赖求导。下一轮整帧迭代再重算匹配和噪声。

<a id="s16"></a>

## 16 为什么三个点组装出五行六列

<a id="s16-1"></a>

### 16.1 每个匹配点先返回一条结果记录

匹配函数的 `KNearestRes` 保存该点是否有效、创新和雅可比。一个平面匹配产生一维创新与 1×6 雅可比；一个 NDT 匹配产生三维创新与 3×6 雅可比。

当前点优先尝试平面；平面失败且 NDT 开启时再尝试 NDT。单个点不会同时贡献这两类匹配。

<a id="s16-2"></a>

### 16.2 点数与观测行数

若有 $N_P$ 个平面点、$N_N$ 个 NDT 点：

$$
N_{\mathrm{match}}=N_P+N_N,\qquad
M=N_P+3N_N
$$

两个平面点加一个 NDT 点时：

| 行 | 来源 | 要求 |
| --- | --- | --- |
| 1 | A 的平面匹配 | 消除 A 的法向距离误差 |
| 2 | B 的平面匹配 | 消除 B 的法向距离误差 |
| 3 | C 的 NDT 匹配 | 消除第一个白化分量 |
| 4 | C 的 NDT 匹配 | 消除第二个白化分量 |
| 5 | C 的 NDT 匹配 | 消除第三个白化分量 |

三点共五行。NDT 的“分量 1、2、3”在一般白化后不能简单叫原始 x、y、z 误差。

<a id="s16-3"></a>

### 16.3 六列代表六个直接影响点云几何的运动量

$$
H=
\begin{bmatrix}
H_A\\H_B\\H_C
\end{bmatrix}\in\mathbb R^{5\times6},
\qquad
z=
\begin{bmatrix}
z_A\\z_B\\z_C
\end{bmatrix}\in\mathbb R^5
$$

列顺序固定为三维右旋转误差、三维世界位置误差。速度、偏置等不直接出现在这次几何误差中，因此完整雅可比的其余列为零：

$$
\bar H=\begin{bmatrix}H&0_{M\times18}\end{bmatrix}\in\mathbb R^{M\times24}
$$

<a id="s16-4"></a>

### 16.4 ObsShared 中三个字段的角色

| 字段 | 尺寸 | 内容 |
| --- | --- | --- |
| `pt_h` | M×6 | 白化后几何雅可比 |
| `pt_z` | M×1 | 白化后的反向误差需求 |
| `pt_R` | M×1 | 最终观测协方差 V 的对角元素 |

`pt_R` 这个名称中的 R 不是旋转矩阵；本文统一将该观测协方差记为 V。只存对角线可以避免持续保存大的 M×M 稠密观测噪声矩阵。

对应 [ObsShared 定义](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/eskf.h) 和 [predictUpdatePoint 组装](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L637)：

```cpp
size_t rows = p2p_results.size() + 3 * ndt_results.size();
obs_shared.pt_h.resize(rows, 6);
obs_shared.pt_z.resize(rows);
obs_shared.pt_R.resize(rows);
```

平面结果逐行填，NDT 每次用 `block<3,6>` 和 `segment<3>` 填三行。第二阶段整帧也按同样的规则堆叠。

<a id="s16-5"></a>

### 16.5 鲁棒核如何变成观测方差

对白化创新块 $z_i$，令核尺度为 $\kappa_i$，Cauchy 权重：

$$
w_i=\frac1{1+\|z_i\|^2/\kappa_i^2},\qquad
\widetilde w_i=\max(w_i,10^{-6})
$$

代码将其变成观测方差：

$$
V_i=\frac1{\widetilde w_i}I_{d_i},
\qquad d_i=1\text{ 或 }3
$$

平面为一维，NDT 为三维，NDT 三行共用一个块权重。误差越大，权重越小，观测方差越大，对求解的影响越弱。

本例使用 $\kappa_P=3$、$\kappa_N=5$。它们是鲁棒核尺度，与第 13 节的法向协方差系数 cA、cB 不同。

<a id="s16-6"></a>

### 16.6 六列怎样修正完整 24 维状态

增益尺寸为 24×M，计算中会使用完整 P 的前六列：

$$
P\bar H^T=P[:,0{:}6]H^T
$$

因此速度也可能得到修正：

$$
\widehat{\delta v}=K_vz
$$

这取决于 P 中速度与位置、姿态的互协方差。并非必须在 H 中直接写一个速度列，才能间接修正速度。

<a id="s16-7"></a>

### 16.7 五行为什么不足以独立确定六维位姿

一个 5×6 矩阵的秩最多为 5。即使每行都有六个非零数，仍至少存在一个组合方向 u，使 $Hu=0$。

非零系数表示“参与影响”，秩则表示“有多少独立信息”。滤波器还能给出确定修正，是因为求解包含 P 的先验信息。若只试图求无先验的 $(H^TH)^{-1}$，就会遇到秩不足。

**自测：**10 个平面匹配和 4 个 NDT 匹配，一共有 14 个匹配点，但观测维数是 22，H 为 22×6。

<a id="s17"></a>

## 17 从误差最小化推导滤波更新

<a id="s17-1"></a>

### 17.1 先写出一次线性化的要求

当前误差 e 的目标为零，在当前状态附近：

$$
e(x\boxplus\delta x)\approx e(x)+\bar H\delta x
$$

希望修正后误差接近零，所以：

$$
\bar H\delta x\approx-e(x)=z
$$

白化、鲁棒降权完成后，仍是同类线性关系，只是每一行的尺度与可信度已经改变。

<a id="s17-2"></a>

### 17.2 为什么还要保留预测先验

匹配有噪声，可能有退化方向，不能要求每一行都绝对精确满足。当前预测也提供信息：修正不应在无证据时无限偏离预测。

将局部误差先验视为零均值、协方差 P，观测噪声协方差为 V，可最小化：

$$
J(\delta x)=
\frac12\delta x^TP^{-1}\delta x+
\frac12(z-\bar H\delta x)^TV^{-1}(z-\bar H\delta x)
$$

第一项是偏离预测的代价，第二项是剩余观测误差的代价。这是当前固定匹配与固定权重下的一次局部加权求解。

<a id="s17-3"></a>

### 17.3 对增量求导

对 $\delta x$ 求导并令其为零：

$$
P^{-1}\delta x-\bar H^TV^{-1}(z-\bar H\delta x)=0
$$

整理得到：

$$
(P^{-1}+\bar H^TV^{-1}\bar H)\delta x
=\bar H^TV^{-1}z
$$

于是信息形式增益为：

$$
K=(P^{-1}+\bar H^TV^{-1}\bar H)^{-1}\bar H^TV^{-1},
\qquad \widehat{\delta x}=Kz
$$

这里 “信息” 指协方差的逆：越确定的方向，先验信息越强。

<a id="s17-4"></a>

### 17.4 与常见卡尔曼增益的关系

通过矩阵求逆引理，可以得到等价形式：

$$
K=P\bar H^T(\bar HP\bar H^T+V)^{-1}
$$

小观测维数时，求 M×M 的创新协方差较方便；观测非常多时，用信息形式只需求解 24×24 的核心矩阵。

生产 [updateByPoints](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/eskf.cc#L178) 分成 M=1、1<M≤24、M>24 三种路径。M=1 额外在创新方差中加入 $10^{-6}$；其他分支通过对应矩阵形式求同类增益。

<a id="s17-5"></a>

### 17.5 为什么一行增益乘五个创新就能改位置

本例 K 为 24×5。x 位置对应第 4 行；这一行给出五个创新各自对 x 位置修正的贡献系数：

$$
\widehat{\delta p_x}=\sum_{j=1}^{5}K_{4j}z_j
$$

六个运动分量由同一组约束联合决定，不是每个点各算一份位移再直接平均。完整数值见第 19 节。

<a id="s17-6"></a>

### 17.6 注入状态并收缩不确定性

先执行：

$$
x^+=x^-\boxplus\widehat{\delta x}
$$

再使用当前代码的简化协方差更新：

$$
P^+=P-K\bar HP
$$

由于 H 的后 18 列为零，代码只取相应前六行参与后半部分乘法。当前实现未使用 Joseph 形式，也未在每次状态注入后另做完整 SO(3) 误差重置协方差变换。

<a id="s17-7"></a>

### 17.7 C++ 示例为什么使用 solve

示例里的 LDLT 解线性方程，不显式构造大逆矩阵：

```cpp
const Mat pht = covariance.leftCols(6) * obs.pt_h.transpose();
Mat innovation = obs.pt_h * pht.topRows(6);
innovation.diagonal() += obs.pt_R;
const Eigen::LDLT<Mat> ldlt(innovation);
return {ldlt.solve(pht.transpose()).transpose(), innovation};
```

它实现的是上面的卡尔曼形式。第二阶段 `informationGain()` 用信息形式，也通过线性求解得到 K。两种增益已作数值一致性核验。

<a id="s18"></a>

## 18 数据同步与两阶段更新的工程顺序

<a id="s18-1"></a>

### 18.1 MeasGroup 如何组装

雷达回调将解析后的 `LidarScan` 放入 `lidar_cache_`；IMU 回调先修正时间戳，再放入 `imu_cache_`：

$$
t_j^{\mathrm{imu}}=t_j^{\mathrm{raw}}+\Delta t_{\mathrm{imu}}
$$

`syncPackage()` 取缓存队首扫描，等待最新 IMU 时间覆盖扫描结束，再将可取的、不晚于扫描结束的样本放进 `MeasGroup::imus_`。

这里没有为每个激光点插值生成一条 IMU，也没有统一裁掉所有早于扫描开始的样本；队列消费进度决定当前包里有哪些数据。等于扫描结束的样本是否本次被取出，还受循环外层严格小于条件影响。

<a id="s18-2"></a>

### 18.2 单点时间如何形成

当前类型 3 分支读取绝对 timestamp，缩放成秒：

$$
t_i=c\tau_i,\qquad
t_b=\min_i t_i,\qquad t_{\mathrm{end}}=\max_i t_i
$$

本配置 $c=10^{-9}$，不再加消息头时间。其他雷达分支若使用相对逐点时间，则会与消息头组合，必须按分支区分。

点的 `curvature` 字段复用为量化的相对时间：

$$
\Delta t_i=\frac{\operatorname{round}(500(t_i-t_b))}{500},\qquad
\widehat t_i=t_b+\Delta t_i
$$

时间量化分辨率为 2 ms，不是几何曲率。降采样选取原始点并保留它的时间，随后按该字段排序，相同时间放进一桶。

<a id="s18-3"></a>

### 18.3 第一阶段逐桶执行什么

对桶时间 $\widehat t_i$：

1. 处理包中时间严格早于该桶的 IMU，每条都先预测，再作 IMU 观测更新。
2. 将状态预测到桶时间。
3. 用当前预测位姿将桶内点变到世界系。
4. 在已有地图上优先匹配平面，失败时尝试 NDT。
5. 堆叠本桶的 H、z、V，有约束才调用一次激光更新。
6. 有更新时，用新位姿重算本桶所有点的世界位置与协方差；无更新时保留预测结果。

本桶只有一次非迭代激光更新。一个真实扫描通常包含多个桶，后面的桶会在前面桶更新后的状态上继续推进。

<a id="s18-4"></a>

### 18.4 第一阶段为什么补偿了运动畸变

第 i 个点用其所在桶处理后的位姿投到世界：

$$
y_i^{(1)}=R_i^{(1)}(R_es_i+t_{IL})+p_i^{(1)}
$$

不同采样时刻使用不同的 $R_i^{(1)},p_i^{(1)}$，从而将扫描运动吸收进各点的世界坐标。早期桶保存的结果不会因后面桶更新自动重估。

<a id="s18-5"></a>

### 18.5 反投影统一点云参考时刻

设第一阶段末尾状态为 $R_r,p_r$：

$$
\widetilde b_i=R_r^T(y_i^{(1)}-p_r)
$$

展开后：

$$
\widetilde b_i=
R_r^TR_i^{(1)}(R_es_i+t_{IL})
+R_r^T(p_i^{(1)}-p_r)
$$

第一项包含相对旋转补偿，第二项包含相对平移补偿。这样第二阶段可以固定整帧的参考机体系点云，只调整统一的位姿。

实际 `backpropagate()` 根据新点坐标重新计算单点测量协方差，没有完整反传第一阶段的世界点协方差。这是实现的近似。

<a id="s18-6"></a>

### 18.6 第二阶段每轮重新线性化

进入整帧更新时保存固定先验 $x_0$ 和 P。当前迭代状态 $x_j$ 将固定参考点变到世界：

$$
y_i^{(j)}=R_j\widetilde b_i+p_j
$$

每轮重新匹配、重算噪声、白化和鲁棒权重，然后形成新的 $H_j,z_j,V_j$。点对应和尺度都可能改变。

<a id="s18-7"></a>

### 18.7 迭代公式中的先验差从哪里来

令：

$$
d_j=x_0\boxminus x_j
$$

旋转块为 $\operatorname{Log}(R_j^TR_0)$，其他块为先验值减当前值。在当前切空间近似中，局部目标变为：

$$
J_j(\delta x)=
\frac12(\delta x-d_j)^TP^{-1}(\delta x-d_j)
+\frac12(z_j-\bar H_j\delta x)^TV_j^{-1}(z_j-\bar H_j\delta x)
$$

求导后得到：

$$
\widehat{\delta x}_j=K_jz_j+(I_{24}-K_j\bar H_j)d_j
=K_jz_j+d_j-K_jH_jd_j[0{:}6]
$$

第一轮 $x_j=x_0$，因此先验差为零，只算 $K_0z_0$。后续使用该差值，不能把每轮简单视为新获得一份独立扫描。

当前实现未另外搬运先验在不同 SO(3) 切空间之间的协方差。第一阶段已经使用过同一扫描，其输出点和第二阶段先验也有关联，代码未显式维护这部分相关性。

<a id="s18-8"></a>

### 18.8 收敛与协方差更新

源码检查：

$$
57.3\|\widehat{\delta\theta}\|<0.1,\qquad
100\|\widehat{\delta p}\|<0.1
$$

即旋转小于约 0.1°，平移小于 0.001 m。满足条件或达到最大迭代次数后结束。

中间迭代保持先验 P，只在收敛或最后一次实际执行的更新时收缩协方差。没有约束的轮次跳过更新；若最终一轮没有约束，就不会在该轮执行后验协方差更新。

<a id="s18-9"></a>

### 18.9 状态时间不一定等于发布的扫描结束时间

当前 `process()` 在第一阶段后没有再统一预测到原始 $t_{\mathrm{end}}$，也没有消费包内剩余 IMU。状态通常停在最后保留点的量化时刻，发布仍使用原始扫描结束时间。

过滤、降采样和量化可能使两者不同。下一包同步会清空上一包残留队列，当前代码没有把这些未消费样本放回传感器缓存。

另外，`eskfPredict()` 的协方差跨度由上次更新时间计算，状态跨度由上次预测时间计算。连续无约束桶且期间没有 IMU 更新时，P 已被推进而更新时间未刷新，不能将实际行为解释为严格的不重叠区间传播。

<a id="s18-10"></a>

### 18.10 两阶段开关的实际键名

源码读取 `two_step_lidar_eskf`，缺省为 true；当前默认 YAML 写的是 `enable_second_step_eskf`，这不是该函数读取的键。两阶段当前由默认值开启，不能只改那个未被读取的名字就认定已关闭。

调试时应按函数实际读取和执行分支确认行为，再判断是否需要修改配置。

<a id="s19"></a>

## 19 三个三维点的完整数值演算

这一章将前面分散讲解的公式连续算一遍。先运行第 2 节的 C++ 程序，再按本章的小节比对输出；所有矩阵的未截断版本在参考 JSON 中。

本例的已知条件如下：

- 当前帧只演示 A、B、C 三个一般三维点，三个点处于同一时间桶。
- A、B 匹配历史地图中的两个倾斜平面，C 匹配历史地图中的一个 NDT 分布。历史特征已知，不用这三个当前点重新拟合地图。
- 上一帧状态、P、历史特征协方差是教学输入；Q 使用源码默认值；外参旋转特意取非单位阵，让 xyz 和三轴转动都参与计算。
- 示例执行一次 0.1 s 运动预测和两阶段激光更新；它不连接 ROS，也不额外插入真实扫描中的各次 IMU 观测更新。
- 本例复现匹配成功后的几何计算和滤波更新，不模拟全图近邻搜索；对应关系固定。真实节点还需要执行第 13～18 节的筛选、同步和分桶过程。

表格及矩阵一般显示 6～9 位小数，程序使用双精度原始值。用文中截断数字手算，最后几位出现差异属于正常舍入。

<a id="s19-1"></a>

### 19.1 上一帧状态与运动预测

<a id="s19-1-1"></a>

#### 19.1.1 上一帧状态

上一帧的滚转、俯仰、偏航依次为 5°、−3°、8°，按 $R_z(\mathrm{yaw})R_y(\mathrm{pitch})R_x(\mathrm{roll})$ 构成旋转矩阵。位置和速度为：

$$
p_{k-1}=\begin{bmatrix}0.25&-0.15&0.40\end{bmatrix}^T\ \mathrm m,
\qquad v_{k-1}=\begin{bmatrix}0.30&0.20&-0.10\end{bmatrix}^T\ \mathrm{m/s}
$$

已估计的 IMU 系角速度为 $\omega=(0.10,-0.08,0.12)^T$ rad/s，世界重力为 $g=(0,0,-9.81)^T$ m/s²。为使本次位置预测易于追踪，取比力 $a=-R_{k-1}^Tg$，因此该欧拉积分步中 $R_{k-1}a+g=0$。

<a id="s19-1-2"></a>

#### 19.1.2 预测到激光桶时刻

采用当前代码的离散模型，$\Delta t=0.1$ s：

$$
R^-=R_{k-1}\operatorname{Exp}(\omega\Delta t),\qquad
p^-=p_{k-1}+v_{k-1}\Delta t,\qquad
v^-=v_{k-1}+(R_{k-1}a+g)\Delta t
$$

因此：

$$
p^-=\begin{bmatrix}0.28&-0.13&0.39\end{bmatrix}^T\ \mathrm m,
\qquad v^-=v_{k-1}
$$

$$
R^-=\begin{bmatrix}
0.986777634 & -0.155441986 & -0.045909582 \\
0.150004170 & 0.983140347 & -0.104564845 \\
0.061389329 & 0.096295621 & 0.993457852
\end{bmatrix}
$$

对应的欧拉角约为 $(5.536370,-3.519563,8.643595)$°。这里旋转矩阵确实改变了三条轴，点云也需要做完整旋转。

<a id="s19-1-3"></a>

#### 19.1.3 协方差如何得到

上一帧 $P_0$ 取分块对角阵，八个三维块的每轴方差依次为：

$$
P_0=\operatorname{diag}(0.0004I_3,0.01I_3,0.01I_3,
10^{-6}I_3,10^{-6}I_3,0.0001I_3,0.01I_3,0.0004I_3)
$$

按代码默认值，过程噪声 $Q$ 的非零块分别为速度 20、加速度偏置 0.001、陀螺偏置 0.001、比力 500、角速度 1000，均乘 $I_3$。其余块为零。

$F$ 从 $I_{24}$ 开始，填入非平凡块：

$$
\begin{aligned}
F_{\theta\theta}&=\operatorname{Exp}(-\omega\Delta t),&F_{\theta\omega}&=\Delta tI_3,\\
F_{pv}&=\Delta tI_3,&F_{v\theta}&=-\Delta tR_{k-1}[a]_\times,\\
F_{vg}&=\Delta tI_3,&F_{va}&=\Delta tR_{k-1}.
\end{aligned}
$$

再计算：

$$
P^-=FP_0F^T+\Delta t^2Q
$$

此时位姿的左上 6×6 块为：

$$
P^-_{\mathrm{pose}}=
\operatorname{diag}(0.000404,0.000404,0.000404,0.0101,0.0101,0.0101)
$$

完整 $P^-$ 中还产生了位姿与速度、角速度之间的互协方差，C++ 示例保留这些块，不把滤波器缩减为独立的六维求解。

<a id="s19-2"></a>

### 19.2 三个雷达点如何变到世界系

<a id="s19-2-1"></a>

#### 19.2.1 原始点与外参

三个原始点为：

$$
s_A=\begin{bmatrix}2&1&0.5\end{bmatrix}^T,\quad
s_B=\begin{bmatrix}-1&2&1.5\end{bmatrix}^T,\quad
s_C=\begin{bmatrix}0.8&-1.2&2.2\end{bmatrix}^T
$$

每个点的三个坐标都非零。本例外参旋转取滚转 1°、俯仰 −2°、偏航 3°；它是教学用旋转，不是当前 MID360 配置中的单位外参旋转。平移取：

$$
R_e=\begin{bmatrix}
0.998021197 & -0.052936231 & -0.033932972 \\
0.052304075 & 0.998445562 & -0.019254709 \\
0.034899497 & 0.017441775 & 0.999238615
\end{bmatrix},\qquad
t_{IL}=\begin{bmatrix}-0.011&-0.02329&0.04412\end{bmatrix}^T\ \mathrm m
$$

<a id="s19-2-2"></a>

#### 19.2.2 完整坐标变换

源码先执行雷达到 IMU 的变换，再用预测位姿变到世界系：

```cpp
gs_body.pt = ext_rot_ * pt_lidar + ext_t_;
gs_world.pt = rot_predict * gs_body.pt + pos_predict;
```

将三个点逐行列出，IMU 系点为：

$$
\begin{bmatrix}b_A^T\\b_B^T\\b_C^T\end{bmatrix}=\begin{bmatrix}
1.915139677 & 1.070136357 & 0.630980076 \\
-1.165793116 & 1.892414986 & 1.542961976 \\
0.776287896 & -1.221941774 & 2.249434420
\end{bmatrix}
$$

预测的世界系点为：

$$
\begin{bmatrix}
(y_A^-)^T \\
(y_B^-)^T \\
(y_C^-)^T
\end{bmatrix}=\begin{bmatrix}
1.974504847 & 1.143394834 & 1.237470696 \\
-1.235376056 & 1.394296118 & 2.033531709 \\
1.132693997 & -1.450105599 & 2.554706438
\end{bmatrix}
$$

例如 $y_A^-=R^-b_A+p^-$ 的结果是 $(1.974505,1.143395,1.237471)^T$ m。后面的距离都在同一个世界坐标系中计算。

<a id="s19-3"></a>

### 19.3 两个倾斜平面的距离

<a id="s19-3-1"></a>

#### 19.3.1 地图给出的平面

两个平面的单位法向分别为：

$$
n_A=\frac13\begin{bmatrix}1&2&2\end{bmatrix}^T,\qquad
n_B=\frac13\begin{bmatrix}-2&1&2\end{bmatrix}^T
$$

两个法向长度均为 1，且三个分量均非零。平面中心为：

$$
\begin{bmatrix}q_A^T\\q_B^T\end{bmatrix}=\begin{bmatrix}
1.954504847 & 1.173394834 & 1.277470696 \\
-1.255376056 & 1.364296118 & 1.983531709
\end{bmatrix}
$$

等价的平面方程约为：

$$
\Pi_A:\ x+2y+2z=6.856235907,
\qquad
\Pi_B:\ -2x+y+2z=7.842111648
$$

两个平面均未与坐标平面对齐。

<a id="s19-3-2"></a>

#### 19.3.2 A 点的距离逐项展开

当前点减平面中心得到：

$$
y_A^- - q_A=\begin{bmatrix}0.02&-0.03&-0.04\end{bmatrix}^T\ \mathrm m
$$

按单位法向投影：

$$
e_A=n_A^T(y_A^- - q_A)
=\frac13(0.02)+\frac23(-0.03)+\frac23(-0.04)
=-0.04\ \mathrm m
$$

这里 x、y、z 的差都参与计算。点到面的几何距离是 $|e_A|=0.04$ m，负号表示处在法向的反侧。

点到中心的距离为 $\sqrt{0.02^2+(-0.03)^2+(-0.04)^2}=0.053852$ m，通常不等于点到面的距离。垂足计算为：

$$
f_A=y_A^- -e_An_A
=\begin{bmatrix}1.987838&1.170062&1.264137\end{bmatrix}^T
$$

$f_A$ 在该平面上，且 $y_A^- -f_A$ 与法向平行；平面中心 $q_A$ 不必恰好就是垂足。

<a id="s19-3-3"></a>

#### 19.3.3 B 点的距离

同样有：

$$
y_B^- - q_B=\begin{bmatrix}0.02&0.03&0.05\end{bmatrix}^T
$$

$$
e_B=n_B^T(y_B^- - q_B)
=-\frac23(0.02)+\frac13(0.03)+\frac23(0.05)
=0.03\ \mathrm m
$$

几何距离为 0.03 m，三个坐标差都被投影到了平面法向上。

<a id="s19-4"></a>

### 19.4 噪声如何进入两个平面约束

<a id="s19-4-1"></a>

#### 19.4.1 当前点测量协方差

沿视线的测距标准差为 $\sigma_d=0.04$ m，测角标准差为 $\sigma_\alpha=0.1\pi/180$ rad。对于雷达点 $s$，令 $d=\|s\|$、$u=s/d$：

$$
\Sigma_L=\sigma_d^2uu^T+d^2\sigma_\alpha^2(I_3-uu^T),\qquad
\Sigma_I=R_e\Sigma_LR_e^T
$$

这对应 `calculatePointMeasureCov()` 与外参噪声传播；距离越远，测角误差引起的横向位置噪声越大。

<a id="s19-4-2"></a>

#### 19.4.2 历史平面的参数协方差

本例使用以下已知历史地图不确定性。两个平面的中心协方差基础块为：

$$
C_q=\begin{bmatrix}
0.0009&0.0001&-0.00006\\
0.0001&0.0016&0.00008\\
-0.00006&0.00008&0.0012
\end{bmatrix}
$$

法向噪声只在法向的切平面内变化。记 $c_A=5\times10^{-5}$、$c_B=8\times10^{-5}$、$\gamma_A=1$、$\gamma_B=1.2$：

$$
\Sigma_{nq,i}=\begin{bmatrix}
c_i(I_3-n_in_i^T)&0\\0&\gamma_iC_q
\end{bmatrix},\qquad i\in\{A,B\}
$$

这些矩阵是教学输入；实际仓库用历史地图点及其噪声，增量估计 `plane.cov_nq`。

<a id="s19-4-3"></a>

#### 19.4.3 计算白化尺度

其中预测点、平面中心和三维差 $D_i$ 的含义见 [第 25.1 节](#s25-1)；两类方差为何这样传播、如何逐项代入见 [第 25.2 节](#s25-2)。

令 $D_i=y_i^- -q_i$，按源码传播：

$$
J_{nq,i}=\begin{bmatrix}D_i^T&-n_i^T\end{bmatrix},\qquad
v_{\mathrm{plane},i}=J_{nq,i}\Sigma_{nq,i}J_{nq,i}^T
$$

$$
v_{\mathrm{point},i}=n_i^TR^-\Sigma_{I,i}(R^-)^Tn_i,\qquad
v_i=v_{\mathrm{plane},i}+v_{\mathrm{point},i}+0.01
$$

0.01 是第一阶段代码中的方差下限，不是标准差。代入数值：

| 约束 | 平面方差贡献 | 点方差贡献 | 最终方差 v | 标准差 σ |
| --- | --- | --- | --- | --- |
| A | 0.001433398 | 0.001191677 | 0.012625075 | 0.112361361 |
| B | 0.001386899 | 0.001482407 | 0.012869306 | 0.113442962 |

匹配前的 3σ 门限使用含当前状态不确定性的世界点协方差；本例两点均通过门限。最终白化方差使用上表的点测量与平面参数项。

于是平面创新为：

$$
z_A=-e_A/\sigma_A=0.355994264,\qquad
z_B=-e_B/\sigma_B=-0.264450076
$$

这两个创新已经无量纲；原始米制距离仍分别是 −0.04 m 和 +0.03 m。

<a id="s19-5"></a>

### 19.5 一个倾斜平面怎样影响六个运动分量

<a id="s19-5-1"></a>

#### 19.5.1 点坐标的一阶变化

对 $y=Rb+p$ 使用右扰动：

$$
y(\delta\xi)\approx y-R[b]_\times\delta\theta+\delta p
$$

定义点坐标雅可比：

$$
G=\begin{bmatrix}-R[b]_\times&I_3\end{bmatrix}
$$

对于 A，代入非单位的 $R^-$ 与三维 $b_A$：

$$
G_A=\begin{bmatrix}
0.048951284 & 0.710560288 & -1.353679738 & 1.000000000 & 0.000000000 & 0.000000000 \\
-0.732240613 & 0.294905925 & 1.722326170 & 0.000000000 & 1.000000000 & 0.000000000 \\
1.002374748 & -1.863875106 & 0.118724612 & 0.000000000 & 0.000000000 & 1.000000000
\end{bmatrix}
$$

前三列描述绕机体三轴转动如何影响世界点坐标，后三列是世界平移。

<a id="s19-5-2"></a>

#### 19.5.2 沿平面法向组合三行

平面误差 $e_A=n_A^T(y_A-q_A)$，所以未白化的雅可比是：

$$
H_{A,\mathrm{raw}}=n_A^TG_A
=\begin{bmatrix}
0.196406518 & -0.809126024 & 0.776140609 & 0.333333333 & 0.666666667 & 0.666666667
\end{bmatrix}
$$

例如旋转 x 的系数由 $G_A$ 第一列的三个分量按法向组合：

$$
\frac13(0.048951284)+\frac23(-0.732240613)+\frac23(1.002374748)
=0.196406518
$$

这说明只转机体 x 一点，也会让该点相对倾斜平面的法向距离变化。其余五列按同样的规则计算。

因此 A 的局部距离关系为：

$$
\begin{aligned}
e_A^{\mathrm{new}}\approx -0.04
&+0.196406518\delta\theta_x-0.809126024\delta\theta_y
+0.776140609\delta\theta_z\\
&+0.333333333\delta p_x+0.666666667\delta p_y+0.666666667\delta p_z.
\end{aligned}
$$

**这是一个标量距离，同时依赖六个修正分量。** 要让它趋近零，就要求这六项产生的变化接近 +0.04 m。

最后除以 $\sigma_A$，得到一行 1×6 的 $H_A$。B 用相同过程计算 $n_B^TG_B/\sigma_B$。

<a id="s19-6"></a>

### 19.6 NDT 的三个分量如何计算

<a id="s19-6-1"></a>

#### 19.6.1 地图分布与当前误差

NDT 分布中心为：

$$
\mu_C=\begin{bmatrix}
1.162693997 \\
-1.470105599 \\
2.594706438
\end{bmatrix}
$$

当前点到中心的误差是：

$$
e_C=y_C^- -\mu_C=\begin{bmatrix}-0.03&0.02&-0.04\end{bmatrix}^T\ \mathrm m
$$

这组整厘米偏差是教学输入特意构造的结果，未强制将计算舍入到两位小数，详见 [第 25.3 节](#s25-3)。原始雷达点仍为 $s_C=(0.8,-1.2,2.2)^T$，经过两次坐标变换才得到这里的 $y_C^-$，完整过程见 [第 25.4 节](#s25-4)。

本例子体素有 20 个历史点，超过最小点数 5；点与分布中心相距约 0.05385 m，小于父体素边长一半 0.25 m，满足本例采用的匹配门限。

地图分布协方差和历史点平均噪声取：

$$
C=\begin{bmatrix}
0.0020000 & 0.0003000 & -0.0002000 \\
0.0003000 & 0.0015000 & 0.0002500 \\
-0.0002000 & 0.0002500 & 0.0025000
\end{bmatrix},\qquad \bar\Sigma=\begin{bmatrix}
0.0003000 & 0.0000400 & 0.0000200 \\
0.0000400 & 0.0004000 & -0.0000300 \\
0.0000200 & -0.0000300 & 0.0002500
\end{bmatrix}
$$

两组矩阵均为教学输入，其统计对象、真实地图中的来源以及为何不同于中心均值协方差，见 [第 25.5 节](#s25-5)。

<a id="s19-6-2"></a>

#### 19.6.2 协方差与 Cholesky 白化

代码先合并协方差，再正则化和加入噪声下限：

$$
S_0=C+\bar\Sigma+R^-\Sigma_{I,C}(R^-)^T,
\qquad S=10\operatorname{regularize}(S_0)+0.01I_3
$$

三项合并、正则化、倍率 10 和底噪 0.01 的解释及逐元素计算见 [第 25.6 节](#s25-6)。本例初次线性化得到：

$$
S=\begin{bmatrix}
0.034916000 & 0.000861099 & 0.002376864 \\
0.000861099 & 0.033023298 & -0.004055673 \\
0.002376864 & -0.004055673 & 0.048012293
\end{bmatrix}
$$

非对角项不为零，所以三个方向的不确定性有相关性。它不能被简化为每轴都除以同一个 0.2。

对 $S=LL^T$ 做 Cholesky 分解：

$$
L=\begin{bmatrix}
0.186858235 & 0.000000000 & 0.000000000 \\
0.004608299 & 0.181664695 & 0.000000000 \\
0.012720148 & -0.022647721 & 0.217571991
\end{bmatrix}
$$

求解三角方程 $Lz_C=-e_C$，得到：

$$
z_C=-L^{-1}e_C=\begin{bmatrix}
0.160549520 \\
-0.114165607 \\
0.162576973
\end{bmatrix}
$$

例如前两行可以逐项代入：

$$
0.186858235z_{C,1}=0.03
$$

$$
0.004608299z_{C,1}+0.181664695z_{C,2}=-0.02
$$

先得 $z_{C,1}\approx0.160549520$，再得 $z_{C,2}\approx-0.114165607$，第三行同理。白化后的分量可能混合原始 xyz 误差，仍一共提供三行约束。

NDT 雅可比先用同样的 $G_C=[-R^-[b_C]_\times,I_3]$，再对每列求解三角方程：

$$
H_C=L^{-1}G_C
$$

它的三行一起加入总观测矩阵。

G 的叉乘矩阵展开、H 第一列的三角求解、完整 3×6 数值以及如何参与滤波更新，见 [第 25.9 节](#s25-9)。

<a id="s19-7"></a>

### 19.7 组装五行观测矩阵

按源码先放 A、B 两行，再放 C 的三行，得到：

$$
H=\texttt{pt\_h}=\begin{bmatrix}
1.747990 & -7.201106 & 6.907540 & 2.966619 & 5.933238 & 5.933238 \\
4.237541 & -0.948357 & 4.364840 & -5.876668 & 2.938334 & 5.876668 \\
2.171461 & 12.069742 & 5.807168 & 5.351651 & 0.000000 & 0.000000 \\
-11.525323 & 1.998055 & 5.062817 & -0.135756 & 5.504647 & 0.000000 \\
-7.901761 & -3.407587 & 0.875851 & -0.327011 & 0.572995 & 4.596180
\end{bmatrix}
$$

列顺序为机体旋转 x、y、z，以及世界平移 x、y、z。两个平面行的六个系数均非零。NDT 平移块中的部分零值来自 Cholesky 下三角白化结构，不代表平面与坐标轴对齐。

$$
z=\texttt{pt\_z}=\begin{bmatrix}
0.355994264 \\
-0.264450076 \\
0.160549520 \\
-0.114165607 \\
0.162576973
\end{bmatrix}
$$

每个匹配块的鲁棒权重为：

$$
w_i=\frac1{1+\|z_i\|^2/\kappa_i^2},\qquad
V_i=\frac1{\max(w_i,10^{-6})}I
$$

平面用 $\kappa_i=3$，NDT 用 $\kappa_i=5$。NDT 三行共用一个块权重。最终：

$$
\texttt{pt\_R}=\begin{bmatrix}
1.014081324 \\
1.007770427 \\
1.002609648 \\
1.002609648 \\
1.002609648
\end{bmatrix},
\qquad V=\operatorname{diag}(\texttt{pt\_R})
$$

这里 `pt_R` 只保存观测协方差的对角线，不是三维旋转矩阵。

对应组装代码：

```cpp
obs_shared.pt_h.row(k) = p2p_results[k].J;
obs_shared.pt_z(k) = p2p_results[k].r(0, 0);
obs_shared.pt_R(k) = variance_scale;

obs_shared.pt_h.block<3, 6>(row, 0) = ndt_results[m].J;
obs_shared.pt_z.segment<3>(row) = ndt_results[m].r;
```

<a id="s19-8"></a>

### 19.8 第一阶段求出实际的旋转和平移修正

<a id="s19-8-1"></a>

#### 19.8.1 计算增益

将六列观测补成完整 24 列 $\bar H=[H,0_{5\times18}]$。代码利用零列省略存储，但使用完整 $P^-$：

$$
S_{\mathrm{update}}=\bar HP^-\bar H^T+V,
\qquad K=P^-\bar H^TS_{\mathrm{update}}^{-1}
$$

实际得到的 5×5 创新协方差为：

$$
S_{\mathrm{update}}=\begin{bmatrix}
1.855537 & 0.370096 & 0.142976 & 0.325979 & 0.306746 \\
0.370096 & 1.807898 & -0.308310 & 0.159851 & 0.298540 \\
0.142976 & -0.308310 & 1.366259 & 0.004172 & -0.039169 \\
0.325979 & 0.159851 & 0.004172 & 1.374470 & 0.068138 \\
0.306746 & 0.298540 & -0.039169 & 0.068138 & 1.250593
\end{bmatrix}
$$

增益 $K$ 为 24×5，其中前六行负责姿态和位置修正：

$$
K_{\mathrm{pose}}=\begin{bmatrix}
0.001128772 & 0.001680557 & 0.000828432 & -0.003704460 & -0.003002901 \\
-0.002115204 & 0.000931658 & 0.003976460 & 0.001004943 & -0.000734608 \\
0.000993999 & 0.001018336 & 0.001833489 & 0.001138720 & -0.000208582 \\
0.020388921 & -0.031807164 & 0.030286842 & -0.002276643 & 0.001023604 \\
0.025604939 & 0.008978914 & -0.000918135 & 0.033616033 & -0.005656539 \\
0.024486564 & 0.025105802 & 0.003872789 & -0.010017359 & 0.025787316
\end{bmatrix}
$$

<a id="s19-8-2"></a>

#### 19.8.2 五个创新如何变成六个修正

执行 $\delta x=Kz$。以 x 位置为例，取上面 $K$ 的第 4 行：

$$
\begin{aligned}
\delta p_x={}&0.020388921(0.355994264)
-0.031807164(-0.264450076)\\
&+0.030286842(0.160549520)
-0.002276643(-0.114165607)\\
&+0.001023604(0.162576973)
\approx0.020958613\ \mathrm m.
\end{aligned}
$$

其他行也与同一个五维创新向量作点积，得到：

$$
\delta\theta^{(1)}=\begin{bmatrix}
0.000025136 \\
-0.000595119 \\
0.000215011
\end{bmatrix}\ \mathrm{rad},\qquad
\delta p^{(1)}=\begin{bmatrix}
0.020958613 \\
0.001835913 \\
0.008035681
\end{bmatrix}\ \mathrm m
$$

旋转与平移的六个分量都非零。完整 24 维更新还通过互协方差，修正了世界速度和角速度；这些数值见 JSON 和 C++ 输出。

<a id="s19-8-3"></a>

#### 19.8.3 注入状态

`State::operator+=()` 按右扰动更新旋转，按加法更新位置：

$$
R_1=R^-\operatorname{Exp}(\delta\theta^{(1)}),\qquad
p_1=p^-+\delta p^{(1)}
$$

$$
R_1=\begin{bmatrix}
0.986716694 & -0.155655310 & -0.046492904 \\
0.150153290 & 0.983105449 & -0.104678872 \\
0.062001249 & 0.096307328 & 0.993418715
\end{bmatrix},\qquad p_1=\begin{bmatrix}
0.300958613 \\
-0.128164087 \\
0.398035681
\end{bmatrix}
$$

此时欧拉角约为 $(5.537256,-3.554690,8.652584)$°。注意 $\delta\theta$ 是旋转向量，不能将它的三个分量当成三个欧拉角直接相加。

协方差同时更新为 $P_1=P^- -K\bar HP^-$。

<a id="s19-9"></a>

### 19.9 第二阶段如何继续调整全部位姿

<a id="s19-9-1"></a>

#### 19.9.1 统一点云参考系

第一阶段用更新后的位姿计算世界点 $y_i^{(1)}=R_1b_i+p_1$。`backpropagate()` 再计算：

$$
\widetilde b_i=R_1^T(y_i^{(1)}-p_1)
$$

因为本例三个点在同一时间桶，均使用同一 $R_1,p_1$ 变换，所以反投影后回到相同的 $b_i$。真实多个时间桶的扫描中，反投影会把不同时刻的点统一到参考时刻。

本例还遵循源码近似：第二阶段点协方差用 `calculatePointMeasureCov(tilde_b)` 重新计算，而不是继续使用第一阶段的外参传播结果。

<a id="s19-9-2"></a>

#### 19.9.2 每轮重新计算观测

保存第一阶段结束状态为固定先验 $x_1$，本阶段中间迭代不收缩 $P_1$。当前迭代位姿将固定的 $\widetilde b_i$ 变到世界，重新计算相同对应特征下的距离、噪声、白化和鲁棒权重。

第二阶段平面方差下限改为 0.001。第一次重线性化的创新为：

$$
z^{(2,1)}=\begin{bmatrix}
0.427272206 \\
-0.355959793 \\
0.054335600 \\
-0.121050429 \\
0.129346409
\end{bmatrix}
$$

白化尺度改变了，因此它不能直接与第一阶段白化创新按米比较。

本轮的观测矩阵也已改变：

$$
H^{(2,1)}=\begin{bmatrix}
3.250880 & -13.395917 & 12.852338 & 5.524654 & 11.049307 & 11.049307 \\
7.721764 & -1.708266 & 7.929377 & -10.699700 & 5.349850 & 10.699700 \\
2.180611 & 12.086769 & 5.813259 & 5.358450 & 0.000000 & 0.000000 \\
-11.520273 & 1.977062 & 5.049671 & -0.145371 & 5.500843 & 0.000000 \\
-7.904822 & -3.367974 & 0.898426 & -0.314221 & 0.578772 & 4.593428
\end{bmatrix}
$$

<a id="s19-9-3"></a>

#### 19.9.3 固定先验的迭代公式

增益采用信息形式，数学上与前面的卡尔曼形式等价：

$$
K_j=(P_1^{-1}+\bar H_j^TV_j^{-1}\bar H_j)^{-1}\bar H_j^TV_j^{-1}
$$

第一轮增量为 $K_0z_0$。后续令 $d_j=x_1\boxminus x_j$，包括完整 24 维差值，其中旋转块为 $\operatorname{Log}(R_j^TR_1)$：

$$
\delta x_j=K_jz_j+d_j-K_jH_jd_j[0{:}6]
$$

后两项使每轮都围绕同一个固定先验重新线性化；中间迭代不能简单地把上轮残差当成一份新的独立观测。

实际数值如下，旋转增量单位 rad，位置与位置增量单位 m：

| 迭代 | 旋转增量 δθ | 位置增量 δp | 更新后位置 p | 结果 |
| --- | --- | --- | --- | --- |
| 1 | `[-0.000042109, -0.001553206, -0.000195716]` | `[+0.019782442, +0.002336149, +0.004626618]` | `[+0.320741055, -0.125827938, +0.402662299]` | 继续 |
| 2 | `[-0.000002482, -0.000010068, +0.000001376]` | `[+0.000114149, +0.000050096, +0.000019634]` | `[+0.320855204, -0.125777842, +0.402681933]` | 收敛 |

第二轮的旋转增量范数换成度小于 0.1°，位置增量范数小于 0.001 m，满足源码收敛条件。此时更新一次后验协方差并停止。

最终位姿为：

$$
R_k=\begin{bmatrix}
0.986673033 & -0.155461445 & -0.048042315 \\
0.149798437 & 0.983139268 & -0.104869485 \\
0.063535448 & 0.096275229 & 0.993324885
\end{bmatrix},\qquad p_k=\begin{bmatrix}
0.320855204 \\
-0.125777842 \\
0.402681933
\end{bmatrix}
$$

最终滚转、俯仰、偏航约为 $(5.535941,-3.642767,8.632821)$°。六个自由度均参与计算，但不能据此认为激光的五行约束对六个自由度都独立可观测。

<a id="s19-10"></a>

### 19.10 最终点云与帧间位移

<a id="s19-10-1"></a>

#### 19.10.1 用最终位姿刷新世界点

最终执行 $y_i^{\mathrm{final}}=R_k\widetilde b_i+p_k$：

$$
\begin{bmatrix}
(y_A^{\mathrm{final}})^T \\
(y_B^{\mathrm{final}})^T \\
(y_C^{\mathrm{final}})^T
\end{bmatrix}=\begin{bmatrix}
2.013793190 & 1.147029607 & 1.254157025 \\
-1.197726460 & 1.398286027 & 2.043467958 \\
1.168694335 & -1.446727097 & 2.568780196
\end{bmatrix}
$$

再由这些点更新高斯体素地图，并组装输出点云。最终几何误差如下，单位均为米：

| 误差 | 预测时 | 最终状态 |
| --- | --- | --- |
| 平面 A | -0.040000 | -0.013356 |
| 平面 B | +0.030000 | +0.012854 |
| NDT 分量 1 | -0.030000 | +0.006000 |
| NDT 分量 2 | +0.020000 | +0.023379 |
| NDT 分量 3 | -0.040000 | -0.025926 |

各项不必同时变成零，滤波结果是先验与所有带噪声约束共同作用的折中。有些单个 NDT 分量可能增加，应结合总体加权误差理解，不应要求每个分量都单调下降。

<a id="s19-10-2"></a>

#### 19.10.2 IMU 原点的帧间位移

用最终位置减上一帧位置：

$$
\Delta p_I^W=p_k-p_{k-1}=\begin{bmatrix}
0.070855204 \\
0.024222158 \\
0.002681933
\end{bmatrix}\ \mathrm m
$$

$$
\|\Delta p_I^W\|=0.074929071\ \mathrm m\approx7.493\ \mathrm{cm}
$$

该变化包含预测、第一阶段更新和第二阶段两次迭代。它不同于任何一次单独的 $\delta p$。

当前坐标系相对上一帧的旋转为 $\Delta R=R_{k-1}^TR_k$。其旋转向量为：

$$
\operatorname{Log}(\Delta R)=\begin{bmatrix}
0.009993648 \\
-0.010158570 \\
0.012009779
\end{bmatrix}\ \mathrm{rad}
$$

相对转角约为 1.067770°。它也不同于把三个欧拉角逐分量直接相减。

<a id="s19-10-3"></a>

#### 19.10.3 雷达原点的帧间位移

本例外参平移非零。上一帧和当前帧的雷达原点分别为：

$$
p_{L,k-1}=p_{k-1}+R_{k-1}t_{IL}=\begin{bmatrix}
0.240713462 \\
-0.178617627 \\
0.441289104
\end{bmatrix}
$$

$$
p_{L,k}=p_k+R_kt_{IL}=\begin{bmatrix}
0.311502871 \\
-0.154949780 \\
0.443566287
\end{bmatrix}
$$

所以物理雷达原点的世界系位移为：

$$
\Delta p_L^W=p_{L,k}-p_{L,k-1}=\begin{bmatrix}
0.070789409 \\
0.023667847 \\
0.002277183
\end{bmatrix}\ \mathrm m
$$

$$
\|\Delta p_L^W\|=0.074675920\ \mathrm m\approx7.468\ \mathrm{cm}
$$

两种原点的位移略有差别，来自转动引起的固定外参杆臂运动。雷达完整世界姿态则是 $R_{WL,k}=R_kR_e$。

<a id="s19-11"></a>

### 19.11 五行观测与六个自由度的关系

本例观测矩阵数值秩为 5。六列表示“允许修正哪六个分量”，并不表示有六条独立测量。

存在一个非零方向 $u$ 满足 $Hu=0$；单靠激光线性化观测，沿这个六维组合方向改变位姿不会产生一阶误差变化。当前例子计算的 $\|Hu\|$ 约为 $1.2\times10^{-15}$。

ESKF 之所以仍能给出唯一的有限修正，是因为实际求解包含正定先验：

$$
(P^{-1}+\bar H^TV^{-1}\bar H)\delta x=\bar H^TV^{-1}z
$$

若只求无先验的 $H^TH$ 逆来恢复六维位姿，会遇到秩不足；当前代码没有采用这种做法。

<a id="s20"></a>

## 20 每帧位移到底怎样计算和输出

<a id="s20-1"></a>

### 20.1 先选原点再选表达坐标系

“第 k 帧位移”至少需要说清三个条件：比较哪两帧、追踪哪个传感器原点、用哪个坐标系表示。本文默认比较相邻有效处理帧，原点选 IMU，位移用世界系表达。

$$
\Delta p_{I,k}^W=p_k-p_{k-1}
$$

若要上一帧 IMU 坐标系中的位移，则将同一个物理位移向量换坐标：

$$
\Delta p_{I,k}^{I_{k-1}}=R_{k-1}^T(p_k-p_{k-1})
$$

两者的三个分量通常不同，但长度相同。完整相对位姿是：

$$
\Delta T_{I,k}=T_{WI,k-1}^{-1}T_{WI,k}
=
\begin{bmatrix}
R_{k-1}^TR_k&R_{k-1}^T(p_k-p_{k-1})\\
0&1
\end{bmatrix}
$$

上式平移块已经是在上一帧 IMU 系中的表达，不能直接把它当作世界系的 xyz 差值。

<a id="s20-2"></a>

### 20.2 一帧总位移不等于一次滤波修正

本例的整个位置变化可以逐项相加核验：

$$
\begin{aligned}
p_k-p_{k-1}
={}&(p^- -p_{k-1})
+\widehat{\delta p}^{(1)}
+\widehat{\delta p}^{(2,1)}
+\widehat{\delta p}^{(2,2)}\\
={}&
\begin{bmatrix}0.03\\0.02\\-0.01\end{bmatrix}
+
\begin{bmatrix}0.020958613\\0.001835913\\0.008035681\end{bmatrix}
+
\begin{bmatrix}0.019782442\\0.002336149\\0.004626618\end{bmatrix}
+
\begin{bmatrix}0.000114149\\0.000050096\\0.000019634\end{bmatrix}\\
\approx{}&
\begin{bmatrix}0.070855204\\0.024222158\\0.002681933\end{bmatrix}\ \mathrm m.
\end{aligned}
$$

每个 $\widehat{\delta p}$ 都在校正当前位置；预测项先把上一帧位置向前推进。真实扫描中还穿插 IMU 更新、多个时间桶及相应激光更新，但最终仍通过两帧保存的位置作差。

<a id="s20-3"></a>

### 20.3 雷达原点的杆臂为什么不能忽略

外参 $t_{IL}$ 是雷达原点在 IMU 系中的位置：

$$
p_{L,k}^W=p_k+R_kt_{IL}
$$

所以：

$$
\Delta p_{L,k}^W
=\Delta p_{I,k}^W+(R_k-R_{k-1})t_{IL}
$$

如果 IMU 原点完全不移动，机体只原地转动，只要雷达与 IMU 不在同一点，雷达原点仍然会沿圆弧移动。外参旋转 $R_e$ 决定雷达的朝向，外参平移决定这条杆臂。

若需要雷达自身的完整相对位姿：

$$
T_{WL,k}=T_{WI,k}T_{IL},\qquad
\Delta T_{L,k}=T_{IL}^{-1}\Delta T_{I,k}T_{IL}
$$

<a id="s20-4"></a>

### 20.4 位移长度转角与累计路程

单帧位移长度为：

$$
d_k=\sqrt{(\Delta p_x)^2+(\Delta p_y)^2+(\Delta p_z)^2}
$$

从第 0 帧到第 N 帧的累计折线路程是 $\sum_{k=1}^N d_k$，起终点直线距离是 $\|p_N-p_0\|$。机器人走一圈回到起点，后者接近零，前者仍大于零。

帧间转角应从相对旋转计算：

$$
\phi_k=
\left\|\operatorname{Log}(R_{k-1}^TR_k)\right\|
$$

它的单位是 rad，需要乘 $180/\pi$ 才是度。欧拉角用于展示方便，三个欧拉角直接相减通常不能代替相对旋转的旋转向量。

<a id="s20-5"></a>

### 20.5 当前 ROS 输出使用哪份位姿

[RosInterface::run()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/interface/ros2/ros_interface.cc#L522) 用 `getRotImu()` 和 `getPosImu()` 取得前端状态：

```cpp
backend_->addFrame(
    process_result.cloud_body,
    makeIsometry3d(kilo_->getRotImu(), kilo_->getPosImu()),
    end_time, process_result.match_types, height);
```

随后 `publishOdomTFPath()` 使用相同的 R、p 发布 `/Odometry`、`camera_init -> base` 和 `/path`。这些输出追踪的是 IMU 原点。需要物理雷达原点时，应显式乘外参。

`KILO::process()` 的帧诊断也保存上一有效帧位置并计算位置差。第一张建图帧没有可比较的上一帧；判断连续位移时，应从建立了上一帧基准之后开始。

`ProcessResult::valid=true` 表示数据满足入口条件并走完流程。它并不保证当前帧存在有效激光匹配；匹配全部失败时，位姿仍可能来自预测和已执行的 IMU 更新。应结合成功匹配数、类型、残差和时间戳理解结果。

<a id="s20-6"></a>

### 20.6 关键帧子地图与普通帧

前端处理普通雷达帧；后端再按平移、转角阈值挑选关键帧。当前配置的阈值是 0.3 m、10°。不能只在跨过关键帧阈值时才计算前端位移。

令 $F_k$ 表示第 k 帧的前端世界位姿，$F_s$ 表示所属子地图首帧的前端位姿。子地图内相对位姿为：

$$
A_k=F_s^{-1}F_k
$$

关键帧的机体系点云通过 $A_k$ 变到子地图坐标系并累积；普通帧的前端轨迹仍会保留，供后续恢复逐帧轨迹。

<a id="s20-7"></a>

### 20.7 后端优化后怎样恢复每一帧

因子图主要优化子地图位姿 $B_s$，里程计边来自前端子地图之间的相对位姿，回环验证再提供额外相对约束。对一条测量为 $(R_m,t_m)$ 的边，平移误差为：

$$
e_t=R_a^T(p_b-p_a)-t_m
$$

[RelativePoseFactor](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/backend/factor_graph/ceres_factor.h) 的四元数旋转误差写作：

$$
\widehat q_{ab}=q_a^{-1}q_b,\qquad
e_R=2\operatorname{vec}(q_m\widehat q_{ab}^{-1})
$$

信息权重根据相应平移、转角噪声设置，回环边使用鲁棒核；固定首个节点以消除整体坐标自由度。这里的优化变量不是前端完整 24 维状态。

子地图优化后，[buildBackendTrajectory()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/tool/slam_result_saver.cc#L708) 恢复普通帧：

$$
B_k=B_sA_k=B_sF_s^{-1}F_k
$$

需要后端逐帧位移，就对相邻 $B_k$ 的平移作差；需要后端雷达原点位移，再乘 $T_{IL}$。同一子地图内，各帧共享一个刚体修正，内部相对位姿保持不变；跨子地图边界时，两侧修正可能不同。

当前后端不会把 $B_k$ 回写前端 ESKF。因此前端在线轨迹、Viewer 的显示对齐和导出的后端轨迹应分别辨认，再进行精度比较。

<a id="s21"></a>

## 21 其他模式与附加观测

本节用于补全整个项目的处理链。第一次学习 LIO，可以在完成第 19、20 节后再读；这些模式不会改变“用最终相邻位姿求位移”的方法。

<a id="s21-1"></a>

### 21.1 LO 模式的预测输入

纯雷达 LO 不消费 IMU，用最近两次激光校正后的位姿生成匀速预测输入：

$$
v_{\mathrm{cv}}=\frac{p_c-p_{\mathrm{prev}}}{t_c-t_{\mathrm{prev}}},\qquad
\omega_{\mathrm{cv}}=
\frac{\operatorname{Log}(R_{\mathrm{prev}}^TR_c)}
{t_c-t_{\mathrm{prev}}}
$$

随后：

$$
p^-=p+v_{\mathrm{cv}}\Delta t,\qquad
R^-=R\operatorname{Exp}(\omega_{\mathrm{cv}}\Delta t)
$$

这些输入保存在 LO 的预测缓存中，不应认为必然直接读取 `state_.vel_`。只有本帧至少一次激光更新成功，才刷新该匀速估计。后面的地图匹配、两阶段激光更新和最终位姿差分与主线相通。

惯性模式第 10 节的 F 不能原样套到 LO。LO 使用自己的恒速模型，其过程噪声键 `lo_imu_gyr_process_cov`、`lo_vel_process_cov` 没有回退默认值；启用该模式前需配置。当前默认运行主线是 LIO。

<a id="s21-2"></a>

### 21.2 KILO 模式怎样组装运动学数据

KILO 接收 `HighState`，由 [Kinematics::processing()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/preprocess/kinematics.cc) 填入关节角、关节速度、足端接触状态以及内部 IMU 读数，再形成 `KinImuMeas`。该模式不会同时创建独立 `imu_topic` 订阅。

对一条腿，设关节角为 $q_1,q_2,q_3$，大腿、小腿长度为 $l_t,l_c$，横向偏置为 d，髋偏置为 $o_x,o_y$。令 $f=\pm1$ 区分前后，$l=\pm1$ 区分左右。足端机体系位置为：

$$
\begin{aligned}
x_f&=-l_t\sin q_2-l_c\sin(q_2+q_3)+fo_x,\\
y_f&=ld\cos q_1+l_c\sin q_1\cos(q_2+q_3)
+l_t\cos q_2\sin q_1+lo_y,\\
z_f&=ld\sin q_1-l_c\cos q_1\cos(q_2+q_3)
-l_t\cos q_1\cos q_2.
\end{aligned}
$$

这里 d 是机械几何参数，与第 12 节的激光距离只是重用了字母，不是同一个变量。关节雅可比和足端相对速度为：

$$
J_f=\frac{\partial p_f}{\partial(q_1,q_2,q_3)},\qquad
\dot p_f=J_f\dot q
$$

足端力通过滞回阈值决定是否接触，只有接触足才进入观测。

<a id="s21-3"></a>

### 21.3 接触足为什么能约束速度

若足端不滑动，世界系足端位置 $y_f=Rp_f+p$ 的导数接近零：

$$
\dot y_f=v+R(\omega\times p_f+\dot p_f)\approx0
$$

令 $u_f=\omega\times p_f+\dot p_f$，几何误差为 $e_f=v+Ru_f$，创新为 $z_f=-e_f$。相应非零雅可比块：

$$
H_{f,\theta}=-R[u_f]_\times,\qquad
H_{f,v}=I_3,\qquad
H_{f,\omega}=-R[p_f]_\times
$$

速度块为正单位阵；源码部分旧注释的负号与实际赋值不一致，学习时以预测函数的导数及实际赋值为准。

若有 $N_c$ 个接触足，就将 6 行 IMU 观测和 $3N_c$ 行足端观测组装成 $(6+3N_c)\times24$ 的 `ki_h`，由 `updateByKinImu()` 更新。它补充速度信息，再通过状态传播、互协方差及激光约束影响位置。

<a id="s21-4"></a>

### 21.4 可选气压高度进入哪里

当前配置关闭气压高度。启用后，它进入后端子地图因子图，不直接追加到前端激光 `pt_h` 中。

设子地图位姿为 $(R_s,p_s)$，高度传感器在子地图中的位置为 $s_h$，完成初始基准对齐后的测量高度为 h，偏置为 $b_s$。高度残差为：

$$
r_h=\frac{e_z^T(R_ss_h+p_s)+b_s-h}{\sigma_h},
\qquad e_z=(0,0,1)^T
$$

传感器位置 $s_h$ 已包含对应帧到子地图的变换以及传感器杆臂。相邻有观测节点的偏置随机游走残差为：

$$
r_b=\frac{b_s-b_{\mathrm{prev}}}{q_b\sqrt{\Delta t}}
$$

允许偏置缓慢变化，避免把所有气压变化都解释成机器人高度变化。样本越旧，测量标准差越大：

$$
\sigma_h=
\sqrt{\sigma_0^2+(v_{z,\max}\,\mathrm{age})^2}
$$

实现见 [barometer_factor.h](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/backend/factor_graph/barometer_factor.h)。后端高度约束仍通过 $B_k=B_sF_s^{-1}F_k$ 影响最终恢复轨迹。

<a id="s22"></a>

## 22 对照代码调试与验证

<a id="s22-1"></a>

### 22.1 应按什么顺序打断点

下面的源码均位于项目 `legkilo/src/`，行号对应本文整理时的工作区；后续改代码时优先搜索函数名。

| 想看什么 | 文件与入口 | 应观察的值 |
| --- | --- | --- |
| 雷达数据与原始点时间 | [lidar_processing.cc](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/preprocess/lidar_processing.cc#L160)，`hesaiHandler` | 原始时间单位、最早和最晚时间、曲率中的相对时间 |
| 扫描与 IMU 数据包 | [ros_interface.cc](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/interface/ros2/ros_interface.cc#L403)，`syncPackage` | 扫描起终点、IMU 队列覆盖范围、`MeasGroup` |
| 一帧主流程 | [KILO.cc](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L1003)，`process` | 模式、首帧状态、降采样点、有效输出 |
| 预测时序 | [KILO.cc](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L523)，`eskfPredict` | 状态跨度和协方差跨度各由哪个时间计算 |
| 名义状态与 F | [eskf.cc](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/eskf.cc#L37)，`getFunctionfInertial/getFxInertial` | 预测前 R、a、ω、Δt；八组误差索引 |
| Q 和 P 的预测 | [eskf.cc](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/eskf.cc#L126)，`rebuildProcessNoise/predict` | Q 的五个非零块、完整 24×24 P |
| 单点测量协方差 | [voxel_map_utils.hpp](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/voxel_map_utils.hpp#L279)，`calculatePointMeasureCov` | s、d、角度是否已转成 rad、3×3 结果 |
| 平面约束 | [gaussian_voxel_map.cc](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/gaussian_voxel_map.cc#L317)，`buildPoint2PlaneResidual` | 法向、中心、有符号距离、门限方差、最终白化 |
| NDT 约束 | [gaussian_voxel_map.cc](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/gaussian_voxel_map.cc#L413)，`buildNdtResidual` | 样本数、均值、S、L、三行创新 |
| 当前桶观测堆叠 | [KILO.cc](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L565)，`predictUpdatePoint` | 平面数、NDT 数、M、`pt_h/pt_z/pt_R` |
| 一次激光更新 | [eskf.cc](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/eskf.cc#L178)，`updateByPoints` | K、δx、注入后的 R、p、P |
| 反投影 | [KILO.cc](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L451)，`backpropagate` | 每个世界点及统一参考系后的机体系点 |
| 整帧迭代 | [KILO.cc](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L724)，`predictUpdateCloud` | 固定先验、每轮 H、z、增量、收敛分支 |
| 位姿注入和相减 | [State.cc](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/State.cc#L32)，`State` 运算符 | 旋转右乘、位置加法、旋转 Log 的方向 |
| 发布与后端入队 | [ros_interface.cc](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/interface/ros2/ros_interface.cc#L522)，`run` | IMU 原点位姿、机体系点云、发布时间 |
| 后端逐帧恢复 | [slam_result_saver.cc](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/tool/slam_result_saver.cc#L708)，`buildBackendTrajectory` | $B_sF_s^{-1}F_k$ |

<a id="s22-2"></a>

### 22.2 随时检查矩阵尺寸

| 量 | 尺寸 | 每行或每列表示什么 |
| --- | --- | --- |
| 误差状态 δx | 24×1 | 八组三维误差 |
| P、F、Q | 24×24 | 状态间的不确定性或误差传播 |
| 单点 Σ | 3×3 | 点坐标 xyz 的不确定性 |
| 平面参数 Σnq | 6×6 | 法向三维与中心三维的不确定性 |
| G | 3×6 | 点坐标对六维位姿修正的导数 |
| 平面 H | 1×6 | 一个法向距离对六维位姿的导数 |
| NDT H | 3×6 | 白化后三维误差对六维位姿的导数 |
| 本例 pt_h | 5×6 | 两行平面、三行 NDT |
| 本例 pt_z、pt_R | 5×1 | 创新与等效协方差对角线 |
| 完整 H̄ | 5×24 | H 后追加 18 个零列 |
| 本例更新用 S | 5×5 | 创新协方差，区别于单个 NDT 的 3×3 S |
| 本例 K | 24×5 | 五行创新对 24 维状态修正的影响 |

矩阵相乘前先做尺寸检查。例如 24×5 的 K 乘 5×1 的 z 得到 24×1；不能把 5×6 的 pt_h 直接乘 24×1 的误差状态。

<a id="s22-3"></a>

### 22.3 用一条伪代码串起主线

```text
传感器回调：
    预处理点云，保存扫描范围和每点相对时间
    保存修正时间后的 IMU

主循环：
    syncPackage -> MeasGroup
    检查输入是否足够
    首帧：初始化、建图、建立时钟和位姿基准
    常规帧：
        降采样并按点时间组织桶
        对每个桶：
            消费早于桶时刻的 IMU，执行预测和 IMU 观测更新
            预测到桶时刻
            变换到世界系，匹配历史地图
            组装 ObsShared，执行一次激光更新
            保存这个桶更新后的世界点
        反投影到统一机体系
        若开启第二阶段：
            保存本阶段固定先验
            重算对应、误差、白化、权重、H
            求解迭代修正并注入，直至收敛或上限
        用最终状态刷新世界点并更新地图
        组装 ProcessResult
    读取最终 R、p，计算相邻有效帧位移
    发布在线里程计并向后端入队

后端：
    选择关键帧，累积子地图
    优化子地图位姿
    按 B_k = B_s * inverse(F_s) * F_k 恢复逐帧轨迹
```

这是便于理解的主流程，不代替第 18 节的实际时间边界说明。第一张建图帧与常规更新帧分支不同。

<a id="s22-4"></a>

### 22.4 排查结果前先辨认六种量

| 容易混淆的两种量 | 判断办法 |
| --- | --- |
| 点到面距离与帧间位移 | 前者针对一个点和一个面；后者是两个时刻原点位置之差 |
| 时间增量 Δv 与估计误差 δv | 前者跨时间比较；后者同一时刻比较真实值和估计值 |
| 白化创新与米制距离 | 白化量已除标准差或乘 L 的逆，通常不再以米为单位 |
| R 旋转矩阵与 pt_R | 前者 3×3；后者是 M 维观测协方差对角线 |
| 当前点噪声与 NDT 分布 | 前者描述单点测量不确定性；后者描述历史点的空间分布 |
| 前端在线位姿与后端恢复位姿 | 前者来自 ESKF；后者还包含子地图优化修正 |

还要检查：当前是否有效匹配、时间是否单调、角度是否转成 rad、平面法向是否单位化、世界系和机体系是否混用。

<a id="s22-5"></a>

### 22.5 本文验证了什么

本次整理通过项目 `doc/examples/build` 中的 `cmake .. -DCMAKE_BUILD_TYPE=Release`、`make -j2` 和 `ctest --output-on-failure` 运行 C++ 示例；CTest 的一个示例自检通过。

示例内置检查覆盖：几何雅可比的有限差分、创新符号、两种增益的等价性、五行观测的秩与零空间、矩阵分解成功、最终协方差正定性以及旋转矩阵行列式。最终位移、迭代和其他中间值另通过导出 JSON 与参考结果对比。C++ 有限差分最大误差约 $1.87\times10^{-9}$；该误差来自对几何残差求数值导数时的浮点和步长近似。

此前同一案例的 C++ 与 Python 参考结果对齐了 4083 个数值项，最大绝对差约 $2.31\times10^{-14}$。零空间向量存在正负号等价，有限差分误差则按容差单独检查，不应要求这些数逐字符相等。

这些检查验证教学例子的计算及所复现公式，不代表完成了真实传感器数据集精度评测。程序没有包含 ROS 时序、实际全图搜索及全部运行边界。

<a id="s22-6"></a>

### 22.6 阅读时保留哪些实现边界

源码中值得带着判断阅读的行为已在相应章节解释：

- F 的角速度耦合采用小时间步近似，P 的过程噪声使用 Δt²Q。
- 世界点协方差忽略部分位姿交叉项；反投影后的点噪声使用重新计算的近似。
- 两阶段使用同一扫描，不应把第二阶段解释成新增独立传感器数据。
- 源码协方差更新采用 P−KHP，没有在此实现完整 Joseph 形式与流形误差重置变换。
- 扫描结束时间、最后保留点时间、当前状态时间需要分别核对；无更新桶的协方差推进也有第 18.9 节所述边界。
- 配置是否生效由实际读取键决定；旧注释、旧参数名和数学简写都应回到函数赋值核实。

它们说明“源码当前怎样算”，不改变本手册中标注清楚的教学输入与结果。今后修改实现时，应同时更新示例假设与对应说明。

<a id="s23"></a>

## 23 历次提问索引

这里按问题本身索引，不需要回翻聊天截图。链接指向本手册内的完整解释。

| 你提出的问题 | 先记住的答案 | 去哪里看 |
| --- | --- | --- |
| 整个公式怎样推导，最终怎么得到每帧位移？ | 预测、匹配、观测堆叠、滤波注入，最后对两帧最终位置作差 | [第 3 节](#s3)、[第 19 节](#s19)、[第 20 节](#s20) |
| 数据究竟在哪里组装？ | 原始同步包、观测矩阵和结果包是三个位置 | [第 3.2 节](#s3-2)、[第 18 节](#s18) |
| Hδx≈z 是什么意思，为什么 z=−e？ | 希望更新后误差为零，用一阶展开得到线性修正方程 | [第 14.1～14.4 节](#s14-1) |
| 激光观测矩阵怎样组装？ | 平面匹配各占一行，NDT 匹配各占三行 | [第 16 节](#s16) |
| H 的五行六列各表示什么？ | 五行是误差分量，六列是旋转 xyz 和平移 xyz | [第 16.2～16.3 节](#s16-2)、[第 19.7 节](#s19-7) |
| 能结合代码把公式代入具体数字吗？ | 用 run、assemble、pointGain 和 State::plus 跟踪整次计算 | [第 2.4 节](#s2-4)、[第 19 节](#s19) |
| 应该是点到面的距离，为什么只算 x 或 y？ | 只有轴对齐平面会退化为某一坐标差，一般平面需 xyz 共同投影 | [第 5.3～5.5 节](#s5-3) |
| 要普通三维点与倾斜墙，旋转和平移都调整的例子 | 本例点坐标、法向和外参旋转均为一般三维情况 | [第 19.2～19.6 节](#s19-2) |
| Python 脚本能改成 C++ 吗？ | 已有独立 C++17/Eigen 实现，并保留 Python 参考 | [第 2 节](#s2) |
| 使用 CMakeLists 管理例子 | CMake 创建可执行目标并注册 CTest，示例目录独立构建 | [第 2.1 节](#s2-1) |
| 能不能用 cmake .. 和 make？ | 可以，在 examples 下建立 build，再从 build 执行 | [第 2.2 节](#s2-2) |
| P₀ 为什么是八个三维块？ | 完整误差状态有八组三维量，每组都要给初始不确定性 | [第 7～8 节](#s7) |
| 那八组 P₀ 数字从哪里来？ | 它们是数值例子的先验假设，实际节点初始 P 不同 | [第 8.2～8.4 节](#s8-2) |
| Q 的速度 20 是什么意思，为什么是 20？ | 它是可配置的模型噪声取值，实际加到 P 的是 Δt²×20 | [第 11 节](#s11) |
| F 的符号块怎样对应八组状态？ | 同时按行的被影响误差和列的误差来源查索引 | [第 10.2～10.3 节](#s10-2) |
| 写出完整 F 并解释原因 | 对预测方程的误差作一阶展开得到八行分块矩阵 | [第 10 节](#s10) |
| 速度误差为什么能用速度公式？ | 不是直接套用；把真实速度和估计速度各自传播后相减 | [第 6 节](#s6)、[第 10.5 节](#s10-5) |
| 第零项为什么是 E？ | 右扰动旋转误差表达在机体系中，需要随新机体系换坐标 | [第 10.6～10.8 节](#s10-6) |
| 测距测角协方差公式为什么这样，具体怎么算？ | 径向测距噪声与两个切向角噪声经一阶传播相加 | [第 12 节](#s12) |
| ΣL 与 ΣI 第一个第二个分别是什么？ | 同一个点的测量不确定性，分别在雷达系和 IMU 系表达 | [第 12.1、12.7 节](#s12-1) |
| cA=5×10⁻⁵、cB=8×10⁻⁵、gamma 是什么？ | 是例子构造地图平面参数协方差的取值，非固定算法常数 | [第 13.4 节](#s13-4) |
| 希望汇成比第一份更详细易上手的学习文档 | 按基础、推导、完整演算、源码、练习的顺序学习 | [第 1.2 节](#s1-2)、[第 24 节](#s24) |
| Di是什么，yi qi分别是什么 | D_i 是预测世界点减去地图平面中心所得的三维向量，沿法向投影后才得到点到面距离 | [原提问及详解 25.1](#s25-1) |
| 这两个有什么用（平面方差与当前点方差） | 将平面参数和当前点的两类不确定性转换为距离方差，再共同决定白化尺度 | [原提问及详解 25.2](#s25-2) |
| 这个计算，为什么误差是只有两位小数，这样误差不会很大吗 | 本例为教学而设置整厘米偏移，未将计算结果强制舍入到两位小数 | [原提问及详解 25.3](#s25-3) |
| 教程中不是设置了Sc的坐标是 0.8 -1.2 2.2吗 | s_C 是原始雷达系坐标，残差使用经过两次变换后的世界系 y_C | [原提问及详解 25.4](#s25-4) |
| 这是什么（C 与历史点平均噪声 Σ̄） | C 统计历史点的位置分布，Σ̄ 是各历史点测量协方差的平均值 | [原提问及详解 25.5](#s25-5) |
| 这个公式什么意思（S₀ 与 S） | 先合并分布和测量协方差，再正则化、乘 10 并添加 0.01I 底噪 | [原提问及详解 25.6](#s25-6) |
| 分解的目的是什么，为什么要分解 | Cholesky 得到可用于白化的下三角 L，方便稳定地求解归一化误差 | [原提问及详解 25.7](#s25-7) |
| 这句话什么意思（白化后可以直接用普通平方和评价误差） | wᵀw 与 eᵀS⁻¹e 等价，噪声权重已通过白化包含在 w 中 | [原提问及详解 25.8](#s25-8) |
| 这是怎么计算的，有什么用（H_C=L⁻¹G_C） | 先求点坐标对六维位姿的导数，再与误差一起白化，提供三行观测 | [原提问及详解 25.9](#s25-9) |

| 为什么要将Vi这样处理 | 白化后以单位协方差为基础，再用鲁棒权重的倒数放大方差，降低大残差匹配的影响 | [2026 年 12 月 2 日追问 26.1](#s26-1) |
| 这两个是什么公式（S 与 K） | 分别计算新息协方差与卡尔曼增益，再用 Kz 求状态修正 | [2026 年 12 月 2 日追问 26.2](#s26-2) |
| 现在的新息是怎么计算的 | 本例平面取 −e/σ，NDT 解 Lz=−e，pt_z 已经是白化新息 | [2026 年 12 月 2 日追问 26.3](#s26-3) |
| 前面经过哪些步骤，为什么能计算出新息 | 预测位姿、坐标变换、地图匹配、计算几何误差，最后取反并白化 | [2026 年 12 月 2 日追问 26.4](#s26-4) |
| 这是什么意思（五个创新变成六个修正） | K 的每一行都与五维新息作点积，结合先验得到六个局部位姿修正 | [2026 年 12 月 2 日追问 26.5](#s26-5) |
| 这里的s是什么 | S_update 是五维新息的协方差，需与 NDT 白化前的三维协方差 S 区分 | [2026 年 12 月 2 日追问 26.6](#s26-6) |
| p本来是不是协方差，为什么还要运算 | P 描述状态误差，需通过 HPHᵀ 传播到观测空间，再加观测噪声 | [2026 年 12 月 2 日追问 26.7](#s26-7) |
| h描述的是状态的变化影响观测的变化吗 | H 描述局部状态变化对预测观测的影响；本例是白化几何误差的导数 | [2026 年 12 月 2 日追问 26.8](#s26-8) |

<a id="s24"></a>

## 24 练习答案与学习检查

<a id="s24-1"></a>

### 24.1 先独立回答再看下一节

1. 雷达点 $s=(2,1,0.5)^T$ 的距离 d 和单位视线向量 u 是多少？
2. 当 $n=(1,2,2)^T/3$、$y-q=(0.02,-0.03,-0.04)^T$ 时，有符号点到面距离是多少？实际距离是多少？
3. 如果某点沿法向的误差为 −0.04 m、总方差为 0.0126250754667 m²，白化创新是多少？为什么为正？
4. 有 2 个平面匹配和 1 个 NDT 匹配，匹配点数、观测维数和 pt_h 尺寸分别是多少？
5. 速度噪声块为 20I，Δt=0.01 s，仅过程噪声项给速度方差加多少？直接噪声项的标准差是多少？
6. 估计速度 3 m/s、真实速度 3.2 m/s；估计加速度 1 m/s²、真实加速度 1.1 m/s²，经过 0.1 s 后，时间增量与新估计误差分别是多少？
7. 机体绕 z 正向转 90°，不考虑新角速度误差；旧旋转误差是 (0.01,0,0) rad，用新机体系表达是多少？
8. 距离从 5 m 变成 10 m，角度标准差不变；切向位置标准差、切向位置方差各扩大多少倍？
9. 把平面中心协方差乘 gamma=1.2，标准差是乘 1.2 还是乘 sqrt(1.2)？
10. 本例第一阶段位置修正是 (0.020958613,0.001835913,0.008035681) m。它是不是本帧总位移？
11. 5×6 的 H 六列都非零，它一定能单独确定六维位姿吗？
12. 若 IMU 原点位置不变，但机体转动且 t_IL 非零，雷达原点一定不移动吗？

<a id="s24-2"></a>

### 24.2 参考答案

| 题号 | 答案与推理 |
| --- | --- |
| 1 | d=√5.25≈2.291287847 m；u≈(0.872871561,0.436435780,0.218217890)。 |
| 2 | e=(0.02−0.06−0.08)/3=−0.04 m；实际几何距离是其绝对值 0.04 m。 |
| 3 | z=−e/√V=0.04/0.112361361≈+0.355994264。目标为零，因此创新取当前误差的反号。 |
| 4 | 匹配点数 3，M=2+3×1=5，pt_h 为 5×6。 |
| 5 | 每轴增加 20×0.01²=0.002 (m/s)²；对应单独噪声贡献的标准差 √0.002≈0.04472136 m/s。总 P 还包括 FPFᵀ。 |
| 6 | 估计时间增量 Δv_est=0.10 m/s；真实时间增量 Δv_true=0.11 m/s；新误差 δv_new=3.31−3.10=0.21 m/s。 |
| 7 | (0,−0.01,0) rad，因为 E 是该机体转动的逆旋转。这里忽略了其他误差源。 |
| 8 | 标准差扩大 2 倍，方差扩大 4 倍。公式分别为 dσα 和 d²σα²。 |
| 9 | 标准差乘 √1.2≈1.095445。gamma 直接缩放的是协方差。 |
| 10 | 不是；本帧还包含预测和第二阶段修正，总位移约 (0.070855204,0.024222158,0.002681933) m。 |
| 11 | 不能保证；秩最多为 5，本例恰为 5。需要先验等其他信息才得到有限唯一修正。 |
| 12 | 不一定；雷达原点位移为 (R_k−R_(k−1))t_IL，杆臂可能随转动而移动。 |

<a id="s24-3"></a>

### 24.3 用程序做三个小实验

这些实验用于观察变量关系，建议复制一个新的示例源文件再修改，保留原例子及其自检基准。

**实验一：只改变点到面的有符号误差。** 在 `makeInputs()` 中沿平面 A 法向移动其中心，保持法向和其他特征不变。运行后先观察 A 的原始距离，再观察白化创新与最终修正。改变中心也可能影响平面参数方差的投影项，不能预期所有矩阵完全不变。

**实验二：改变预测先验的不确定性。** 只把 P₀ 的位置方差从 0.01 改为 0.001，保持测量不变。对比更新前后位置与 K 的位置行。先验更强时，通常更不愿远离预测位置；由于多维耦合，不必要求每个分量都按同一比例缩小。

**实验三：从一般倾斜平面退化为轴对齐平面。** 将 nA 设为 (1,0,0)，重新定义对应平面中心。先检查原始误差是否变成 yx−qx，再检查旋转导数。即使平移导数只保留 x 项，转动仍可能通过改变点的 x 坐标影响距离。

修改输入之后，原参考 JSON 的数值不再是新例子的预期结果。若内置自检失败，应读取具体提示，核对有限差分、秩、分解或正定性等条件是否仍然成立；不要为了让程序通过而直接删除检查。

<a id="s24-4"></a>

### 24.4 关键词回查

| 术语 | 在本项目中怎样理解 |
| --- | --- |
| 名义状态 | 当前实际保存的 R、p、v、偏置、g、a、ω |
| 误差状态 | 描述真实状态相对名义状态的小偏差，用于线性传播和求修正 |
| 先验 | 本次观测更新前的状态与协方差 |
| 后验 | 吸收本次观测后的状态与协方差 |
| 残差或几何误差 | 当前预测相对地图几何关系的偏离，本文记 e |
| 创新 | 交给滤波更新的目标差，本文统一 z=−e，必要时已白化 |
| 雅可比 | 每个误差分量对每个小状态修正的局部变化率 |
| 白化 | 用噪声尺度归一化误差和雅可比，比较不同方向和不同观测的可信程度 |
| 鲁棒核 | 降低较大归一化误差的权重，减小异常匹配影响 |
| 时间桶 | 按点的相对时间组织的一组点，用于时序预测和更新 |
| 去畸变 | 将扫描中不同时刻测得的点统一到一个参考坐标系 |
| 点到面匹配 | 用一个法向距离约束当前位置和姿态 |
| NDT 匹配 | 用历史局部三维分布约束当前点，产生三维白化误差 |
| 关键帧 | 后端按运动阈值选出的代表帧，不等于前端仅处理这些帧 |

<a id="s24-5"></a>

### 24.5 如何判断已经掌握主线

能在不看公式的情况下回答这六件事，就可以开始针对真实数据调试：

1. 从一个雷达原始点写出它的 IMU 系坐标和世界系坐标。
2. 对一般倾斜平面算出有符号距离，并说明为什么不能只减一个坐标。
3. 解释 H 的一行、六列和 z 的正负号，并用程序找到实际赋值。
4. 根据八组误差指出完整 F 的位置、速度、旋转行各在传播什么。
5. 分清 P、Q、单点协方差、地图协方差和观测协方差。
6. 从两帧最终位姿算出 IMU 位移、雷达位移及相对转角，辨认前端和后端结果。

与原文档的关系：本手册将 [第一份前端学习文档](FRONTEND_LEARNING_GUIDE_CN.md)、[逐帧位移公式推导](FRAME_DISPLACEMENT_DERIVATION_CN.md) 和 [三点数值案例](THREE_POINT_INCLINED_PLANES_EXAMPLE_CN.md) 中相关内容重新组织成连续教材；完成主线学习不需要同时打开这三份旧文档。

<a id="s25"></a>

## 25 最近追问逐条详解

本章保留初版手册完成之后的 9 个技术问题原句。对于“这是什么”“这个公式”等依赖截图的问题，先重写截图中的对象，再完整解释，因此不用回看聊天也能理解。关于 Cholesky 的“继续”合并在第 25.7 节；对“普通平方和”的选中追问在第 25.8 节单独展开。

所有数值沿用同一组三点例子：A、B 匹配历史倾斜平面，C 匹配历史 NDT 分布。表中坐标、方差、误差和位移分别标明对象，不把教学输入当成真实传感器统计结果。

| 原提问 | 对应详解 |
| --- | --- |
| Di是什么，yi qi分别是什么 | [25.1 平面中心与预测点的三维偏移](#s25-1) |
| 这两个有什么用 | [25.2 两类距离方差与白化尺度](#s25-2) |
| 这个计算，为什么误差是只有两位小数，这样误差不会很大吗 | [25.3 教学偏移与数值精度](#s25-3) |
| 教程中不是设置了Sc的坐标是 0.8 -1.2 2.2吗 | [25.4 从原始点到世界点的两次变换](#s25-4) |
| 这是什么 | [25.5 地图分布协方差与历史点平均噪声](#s25-5) |
| 这个公式什么意思 | [25.6 NDT 总协方差的构造](#s25-6) |
| 分解的目的是什么，为什么要分解 | [25.7 Cholesky 分解与白化](#s25-7) |
| 这句话什么意思 | [25.8 普通平方和与加权误差](#s25-8) |
| 这是怎么计算的，有什么用 | [25.9 NDT 雅可比的计算与作用](#s25-9) |

<a id="s25-1"></a>

### 25.1 Di是什么 yi和qi分别是什么

**原提问：**

> Di是什么，yi qi分别是什么

截图出自平面约束的白化尺度计算，使用：

$$
D_i=y_i^- -q_i,\qquad
J_{nq,i}=\begin{bmatrix}D_i^T&-n_i^T\end{bmatrix}
$$

这里 $D_i$ 是三维偏移向量，表示从地图平面中心指向当前预测点的位移。

| 符号 | 含义 | 坐标系与尺寸 |
| --- | --- | --- |
| $s_i$ | 雷达测得的第 i 个原始点 | 雷达系，3×1 |
| $b_i=R_es_i+t_{IL}$ | 原始点经过外参变换后的坐标 | IMU 系，3×1 |
| $y_i^-=R^-b_i+p^-$ | 经过更新前预测位姿变换后的点坐标 | 世界系，3×1 |
| $q_i$ | 第 i 个点匹配到的历史平面中心 | 世界系，3×1 |
| $D_i=y_i^- -q_i$ | 从平面中心到预测点的三维偏移 | 世界系，3×1 |
| $n_i$ | 匹配平面的单位法向 | 世界系，3×1，无量纲 |

$y_i^-$ 上标的减号表示观测更新前的预测值；它不是将坐标取负。i 表示当前匹配点的编号，两个当前点也可能匹配到同一个历史平面。

本章的 $D_i$ 是三维向量。第 13.5 节局部定义的 $D_j$ 是法向对历史点的导数矩阵，尺寸为 3×3；两处重用字母，应按定义和尺寸区分，不能代入彼此的公式。

**用 A 点逐项相减。**

$$
y_A^-=
\begin{bmatrix}
1.974504847\\1.143394834\\1.237470696
\end{bmatrix},\qquad
q_A=
\begin{bmatrix}
1.954504847\\1.173394834\\1.277470696
\end{bmatrix}
\quad(\mathrm m)
$$

$$
D_A=y_A^- -q_A=
\begin{bmatrix}0.02\\-0.03\\-0.04\end{bmatrix}\ \mathrm m
$$

它的三个分量表示：从中心出发，沿世界 x 移动 2 cm，沿 y 移动 −3 cm，沿 z 移动 −4 cm，抵达当前预测点。

**三维偏移与点到面距离的关系。**

点到面的有符号距离需要沿单位法向投影：

$$
e_A=n_A^TD_A,\qquad
n_A=\frac13\begin{bmatrix}1\\2\\2\end{bmatrix}
$$

$$
e_A=\frac13(0.02)+\frac23(-0.03)+\frac23(-0.04)
=-0.04\ \mathrm m
$$

因此实际几何距离是 $|e_A|=0.04$ m，而点到平面中心的距离是：

$$
\|D_A\|=\sqrt{0.02^2+0.03^2+0.04^2}
\approx0.053851648\ \mathrm m
$$

两者不同，因为 $q_A$ 是拟合平面中心，通常不等于预测点在平面上的垂足。垂足可由 $y_{\perp,A}=y_A^- -e_An_A$ 求出。沿平面的偏移会改变点到中心的距离，却不会改变点到面的距离。

对应生产代码 [buildPoint2PlaneResidual()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/gaussian_voxel_map.cc#L317)：

```cpp
Eigen::Vector3d diff = p_world - cur_voxel->plane.center;
double d = normalT * diff;
```

这里 `diff` 对应 $D_i$，`d` 对应有符号距离 $e_i$。

<a id="s25-2"></a>

### 25.2 平面方差与当前点方差有什么用

**原提问：**

> 这两个有什么用

截图中的两组公式是：

$$
J_{nq,i}=\begin{bmatrix}D_i^T&-n_i^T\end{bmatrix},\qquad
v_{\mathrm{plane},i}=J_{nq,i}\Sigma_{nq,i}J_{nq,i}^T
$$

$$
v_{\mathrm{point},i}
=n_i^TR^-\Sigma_{I,i}(R^-)^Tn_i,\qquad
v_i=v_{\mathrm{plane},i}+v_{\mathrm{point},i}+0.01
$$

它们把两种来源的不确定性，都转换成同一个标量距离的方差，决定这条平面观测有多可信。

| 量 | 不确定性来源 | 结果 |
| --- | --- | --- |
| $\Sigma_{nq,i}$ | 历史地图的平面法向和中心 | 6×6 的参数协方差 |
| $v_{\mathrm{plane},i}$ | 上述平面参数误差对距离的影响 | 标量，m² |
| $\Sigma_{I,i}$ | 当前点的测距、测角误差，已转到 IMU 系 | 3×3 的点测量协方差 |
| $v_{\mathrm{point},i}$ | 当前点测量误差沿平面法向的影响 | 标量，m² |
| $v_i$ | 合并上述两项并添加阶段底噪 | 最终用于白化的距离方差，m² |

**为什么法向和中心的导数是这两块？**

暂时固定当前点，平面距离为：

$$
e=n^T(y-q)
$$

当法向和中心分别发生小变化 $\delta n,\delta q$ 时：

$$
\begin{aligned}
e+\delta e
&=(n+\delta n)^T(y-q-\delta q)\\
&\approx e+(y-q)^T\delta n-n^T\delta q.
\end{aligned}
$$

忽略二阶项后：

$$
\delta e\approx
\begin{bmatrix}D^T&-n^T\end{bmatrix}
\begin{bmatrix}\delta n\\\delta q\end{bmatrix}
=J_{nq}\delta\eta
$$

于是按线性协方差传播：

$$
\operatorname{Cov}(\delta e)
=J_{nq}\operatorname{Cov}(\delta\eta)J_{nq}^T
=J_{nq}\Sigma_{nq}J_{nq}^T.
$$

对于 A 点：

$$
J_{nq,A}=
\begin{bmatrix}
0.02&-0.03&-0.04&-\frac13&-\frac23&-\frac23
\end{bmatrix}
$$

这是 1×6 的行向量。1×6、6×6、6×1 相乘，最终恰好得到一个距离方差。

**当前点协方差为什么左右乘法向？**

先将点测量协方差转到世界系：

$$
\Sigma_{\mathrm{meas},W}=R^-\Sigma_I(R^-)^T
$$

固定平面时，点误差 $\delta y$ 对距离的影响为 $\delta e=n^T\delta y$，所以：

$$
v_{\mathrm{point}}=n^T\Sigma_{\mathrm{meas},W}n
$$

它取出点误差在法向上的方差。沿平面的扰动不会改变距离，垂直平面的扰动才会直接改变距离。

**A 点的实际数值与作用。**

本例平面参数协方差没有法向与中心之间的交叉块，因此可展开：

$$
\begin{aligned}
v_{\mathrm{plane},A}
&=c_A\left(\|D_A\|^2-(n_A^TD_A)^2\right)+n_A^TC_qn_A\\
&=5\times10^{-5}(0.0029-0.0016)+0.001433333333\\
&\approx0.001433398333\ \mathrm{m}^2.
\end{aligned}
$$

当前点投影方差及最终白化尺度为：

$$
\begin{aligned}
v_{\mathrm{point},A}&=0.001191677133\ \mathrm{m}^2,\\
v_A&=0.001433398333+0.001191677133+0.01\\
&=0.012625075466\ \mathrm{m}^2,\\
\sigma_A&=\sqrt{v_A}\approx0.112361361\ \mathrm m.
\end{aligned}
$$

用它同时缩放距离和雅可比：

$$
z_A=-\frac{e_A}{\sigma_A}
=\frac{0.04}{0.112361361}
\approx0.355994264,\qquad
H_A=\frac{H_{A,\mathrm{raw}}}{\sigma_A}
$$

在其他条件相同的比较中，方差较大的观测通常提供较弱信息。其单条观测的平方代价为：

$$
\left(\frac{e}{\sigma}\right)^2=\frac{e^2}{v}
$$

截图中的 0.01 是第一阶段添加的方差底噪，单位为 m²，单独对应 0.1 m 的标准差；它不是 0.01 m 的位置误差。源码执行相加，不是把 v 截断到 0.01。

实际源码另有白化倍率参数，本例平面倍率取 1。匹配门限阶段的点协方差可能包含位姿不确定性，最终白化这里使用旋转后的当前点测量协方差，两处不可混用；详见第 14.5～14.6 节。

源码对应仍是 [buildPoint2PlaneResidual()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/gaussian_voxel_map.cc#L317) 中的 `sigma2_plane`、`var_point_R` 和 `var_R`。教学例子的同类赋值见 [assemble()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/doc/examples/inclined_planes_numeric.cpp#L253)。

<a id="s25-3"></a>

### 25.3 误差为什么只有两位小数

**原提问：**

> 这个计算，为什么误差是只有两位小数，这样误差不会很大吗

截图显示：

$$
e_C=y_C^- -\mu_C=
\begin{bmatrix}-0.03\\0.02\\-0.04\end{bmatrix}\ \mathrm m
$$

这三个数是例子特意构造的整厘米偏移，计算没有强制只保留两位小数。

在 [makeInputs()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/doc/examples/inclined_planes_numeric.cpp#L224) 中：

```cpp
in.ndt_mean = in.world[2] + Vec3(.03, -.02, .04);
```

`in.world[2]` 是 C 点的预测世界坐标。因此教学输入定义的是：

$$
\mu_C=y_C^-+
\begin{bmatrix}0.03\\-0.02\\0.04\end{bmatrix}
$$

代入 $e_C=y_C^- -\mu_C$，自然得到 $(-0.03,0.02,-0.04)^T$。这些简单小数由输入关系产生，并非先算出任意长小数再取两位。

逐坐标相减可核对：

```text
x： 1.132693997 − 1.162693997 = −0.030000000 m
y：−1.450105599 − (−1.470105599) = +0.020000000 m
z： 2.554706438 − 2.594706438 = −0.040000000 m
```

**区分数值大小、显示位数与计算精度。**

| 说法 | 实际含义 |
| --- | --- |
| 误差为 0.03 m | 当前几何关系偏离 3 cm，是数值大小 |
| 写成 0.03 或 0.030000000 | 末尾零省略与否不改变这个数的数学值 |
| 把 0.034876215 舍入成 0.03 | 真正丢弃了有效小数，产生约 4.88 mm 的舍入误差 |
| 使用 double 运算 | 通常可表示约 15～16 位十进制有效数字；不等于传感器就有如此高的物理精度 |

若对任意米制分量按最接近值强制舍入到两位小数，每轴可能引入最多约 0.005 m，即 5 mm 的舍入误差。对高精度计算这值得避免。本例使用 double 计算，普通打印显示 9 位小数，JSON 输出使用 17 位有效数字，均未在更新计算前做这种两位舍入。

二进制浮点不能精确表示所有十进制小数，因此内部可能出现 `-0.030000000000000027` 一类极小尾差；这与厘米级截断不是同一种问题。打印格式也不会回写改变内部变量。

**残差几厘米是否代表定位误差几厘米？**

本例初始 NDT 残差的长度为：

$$
\|e_C\|=\sqrt{0.03^2+0.02^2+0.04^2}
\approx0.053851648\ \mathrm m
$$

这表示预测点与历史分布中心相距约 5.39 cm。它包含当前预测偏离、地图分布形状和测量噪声等因素，不能直接当作整帧的真实定位误差。滤波器还需结合另外两个平面、先验和噪声权重联合求解。

真实系统中的 $\mu_C$ 来自历史入图点统计，不会为保证整厘米残差而按照当前点反向设置。本例这样选输入是为了便于逐项验算。

<a id="s25-4"></a>

### 25.4 原始C点为何从零点八变成世界坐标

**原提问：**

> 教程中不是设置了Sc的坐标是 0.8 -1.2 2.2吗

原始输入始终是：

$$
s_C=\begin{bmatrix}0.8\\-1.2\\2.2\end{bmatrix}\ \mathrm m
$$

它是雷达坐标系中的测量点。计算地图残差时使用的是这个点在世界系中的预测坐标 $y_C^-$，中间经过外参和预测位姿两次变换。

```text
雷达系原始点 s_C
    ↓ 外参旋转 R_e 与平移 t_IL
IMU 系点 b_C
    ↓ 预测姿态 R⁻ 与位置 p⁻
世界系预测点 y_C⁻
    ↓ 减去同一世界系中的地图中心 μ_C
三维几何残差 e_C
```

**第一次变换：雷达系到 IMU 系。**

$$
b_C=R_es_C+t_{IL}
$$

本例外参为：

$$
R_e=
\begin{bmatrix}
0.998021197&-0.052936231&-0.033932972\\
0.052304075&0.998445562&-0.019254709\\
0.034899497&0.017441775&0.999238615
\end{bmatrix},\qquad
t_{IL}=
\begin{bmatrix}-0.011\\-0.02329\\0.04412\end{bmatrix}\ \mathrm m
$$

例如 x 分量为：

$$
\begin{aligned}
b_{C,x}
={}&0.998021197(0.8)
-0.052936231(-1.2)\\
&-0.033932972(2.2)-0.011\\
\approx{}&0.776287896\ \mathrm m.
\end{aligned}
$$

三个分量一起得到：

$$
b_C\approx
\begin{bmatrix}
0.776287896\\-1.221941774\\2.249434420
\end{bmatrix}\ \mathrm m
$$

**第二次变换：IMU 系到世界系。**

$$
y_C^-=R^-b_C+p^-
$$

$$
R^-=
\begin{bmatrix}
0.986777634&-0.155441986&-0.045909582\\
0.150004170&0.983140347&-0.104564845\\
0.061389329&0.096295621&0.993457852
\end{bmatrix},\qquad
p^-=\begin{bmatrix}0.28\\-0.13\\0.39\end{bmatrix}\ \mathrm m
$$

代入后：

$$
y_C^-\approx
\begin{bmatrix}
1.132693997\\-1.450105599\\2.554706438
\end{bmatrix}\ \mathrm m
$$

同一回波点在不同坐标系下的表达放在一起看：

| 名称 | 坐标系 | 本例数值，m |
| --- | --- | --- |
| $s_C$ | 雷达系 | $(0.8,-1.2,2.2)^T$ |
| $b_C$ | IMU 系 | $(0.776287896,-1.221941774,2.249434420)^T$ |
| $y_C^-$ | 世界系 | $(1.132693997,-1.450105599,2.554706438)^T$ |
| $\mu_C$ | 世界系，另一个地图参考位置 | $(1.162693997,-1.470105599,2.594706438)^T$ |

前三行是当前同一个测量点的三种坐标表达；最后一行是地图历史分布中心，不是把当前点重新测量了一次。

**残差必须在相同坐标系中相减。**

$$
e_C=y_C^- -\mu_C=
\begin{bmatrix}-0.03\\0.02\\-0.04\end{bmatrix}\ \mathrm m
$$

不能直接拿雷达系的 $s_C$ 减世界系的 $\mu_C$。虽然两个向量都是三个数，但它们的原点和轴方向不同，直接相减不代表所需的物理位置差。

代码对应 [makeInputs()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/doc/examples/inclined_planes_numeric.cpp#L189) 中的 `in.lidar`、`in.body` 和 `in.world`。本例外参旋转为教学用的非单位旋转；实际 YAML 的单位外参旋转应以第 3.4 节为准，不能混用这两套输入。

<a id="s25-5"></a>

### 25.5 地图分布协方差与历史点平均噪声是什么

**原提问：**

> 这是什么

截图给出地图分布协方差 C 和历史点平均噪声 $\bar\Sigma$：

$$
C=
\begin{bmatrix}
0.0020000&0.0003000&-0.0002000\\
0.0003000&0.0015000&0.0002500\\
-0.0002000&0.0002500&0.0025000
\end{bmatrix},\qquad
\bar\Sigma=
\begin{bmatrix}
0.0003000&0.0000400&0.0000200\\
0.0000400&0.0004000&-0.0000300\\
0.0000200&-0.0000300&0.0002500
\end{bmatrix}
$$

它们都是在世界系中表达的 3×3 协方差矩阵，单位为 m²，但统计对象不同。

| 量 | 统计对象 | 物理含义 |
| --- | --- | --- |
| $\mu$ | 历史点的坐标 | 这群点的中心位置，3×1，单位 m |
| C | 历史点相对中心的位置偏移 | 点在中心周围分散的尺度与方向 |
| $\bar\Sigma$ | 每个历史点自身的点坐标协方差 | 历史点测量及入图传播不确定性的平均水平 |
| $\Sigma_{I,C}$ | 当前 C 点自身的测量协方差 | 当前点在 IMU 系中的测距、测角不确定性 |

这里 C 用作协方差矩阵的名字；下标 C 则用作当前第三个点的编号，按上下文区分。

**C 从历史点的坐标分布得到。**

设这个 NDT 子体素已经积累 N 个历史世界点，记作 $a_1,\ldots,a_N$。使用 a 只是避免与当前查询点 $y_C$ 混淆：

$$
\mu=\frac1N\sum_{j=1}^Na_j,\qquad
C=\frac1N\sum_{j=1}^N(a_j-\mu)(a_j-\mu)^T
$$

本项目使用除以 N 的分布协方差，并采用增量方式维护；不应在照抄数值时擅自改成除以 N−1。

对角线的平方根是世界坐标轴方向上的分布标准差：

| 项 | 方差，m² | 对应标准差 |
| --- | --- | --- |
| $C_{xx}$ | 0.0020 | $\sqrt{0.0020}\approx4.47$ cm |
| $C_{yy}$ | 0.0015 | $\sqrt{0.0015}\approx3.87$ cm |
| $C_{zz}$ | 0.0025 | $\sqrt{0.0025}=5.00$ cm |

例如 x 标准差约 4.47 cm，是在描述这群历史点沿 x 的分散程度，不能直接说成“中心位置估计误差就是 4.47 cm”。

非对角项描述坐标偏移的相关性。例如 $C_{xy}=0.0003$，表示 x、y 偏移具有正相关；$C_{xz}=-0.0002$ 表示负相关。负的非对角项不等于负方差，所有项需作为完整矩阵共同解释。

如果需要严格描述分布的主方向，应对 C 特征分解；对角线标准差只是沿当前世界坐标轴的投影尺度。

**历史点平均噪声不是分布中心协方差。**

设每个历史入图点已有世界系点坐标协方差 $\Sigma_{W,j}$：

$$
\bar\Sigma=\frac1N\sum_{j=1}^N\Sigma_{W,j}
=\frac{\texttt{noise\_sum}}{N}
$$

例如 $\bar\Sigma_{xx}=0.0003$ m²，表示历史点 x 方差的平均值为 0.0003 m²，其平方根约为 1.73 cm。它描述平均噪声方差的尺度，不是“把每个点的标准差先取平均”。

若要推导均值 $\mu$ 的协方差，在各点独立且仅考虑给定点噪声的假设下，应为：

$$
\operatorname{Cov}(\mu)
=\frac1{N^2}\sum_j\Sigma_{W,j}
=\frac{\bar\Sigma}{N}
$$

真实历史点共享位姿误差时还会有相关项。无论如何，代码中的 $\bar\Sigma$ 就是平均点噪声，不能自动替换为上式的中心均值协方差。

当前实现构造 NDT 观测时同时叠加 C、$\bar\Sigma$ 和当前点噪声。C 是对带噪入图点位置统计得到的分布，并不意味着已将测量噪声严格剥离；三项相加是本项目采用的观测协方差模型。

**本例的两组具体数字从哪里来？**

它们在 [makeInputs()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/doc/examples/inclined_planes_numeric.cpp#L224) 中直接作为教学输入赋值：

```cpp
in.ndt_cov << .002, .0003, -.0002,
              .0003, .0015, .00025,
              -.0002, .00025, .0025;
in.ndt_noise_average << .0003, .00004, .00002,
                       .00004, .0004, -.00003,
                       .00002, -.00003, .00025;
```

例子声明该历史分布有 20 个点，以满足匹配有效性条件，但未列出这 20 个点逐个坐标；不能反过来用当前 A、B、C 三个点推算出这两组预设矩阵。真实地图则随历史入图数据不断更新这些统计。

<a id="s25-6"></a>

### 25.6 NDT总协方差公式中的各项有什么作用

**原提问：**

> 这个公式什么意思

截图公式为：

$$
S_0=C+\bar\Sigma+R^-\Sigma_{I,C}(R^-)^T,\qquad
S=10\operatorname{regularize}(S_0)+0.01I_3
$$

最终 S 是一个 3×3 的观测协方差，用来决定 NDT 三维误差的白化尺度。它与 24×24 的状态协方差 P、五行观测组合后的 5×5 创新协方差不是同一个对象。

**先把三部分协方差放到同一坐标系。**

$$
\Sigma_{\mathrm{current},W}=R^-\Sigma_{I,C}(R^-)^T
$$

R 把当前点测量误差从 IMU 系旋转到世界系。$R^-$ 的减号表示预测值；转置 $(R^-)^T$ 是公式右侧的坐标传播因子。

$$
S_0=
\underbrace{C}_{\text{历史点分布}}
+\underbrace{\bar\Sigma}_{\text{历史点平均噪声}}
+\underbrace{\Sigma_{\mathrm{current},W}}_{\text{当前点测量噪声}}
$$

本例 S₀ 为：

$$
S_0=
\begin{bmatrix}
0.002490600007&0.000086109853&0.000237686436\\
0.000086109853&0.002301329782&-0.000405567304\\
0.000237686436&-0.000405567304&0.003800229262
\end{bmatrix}\ \mathrm{m}^2
$$

例如左上元素：

$$
S_{0,xx}
=0.002+0.0003+0.000190600007
=0.002490600007\ \mathrm{m}^2
$$

**regularize 处理什么？**

协方差可能因样本少、局部结构扁平或浮点误差而接近奇异。正则化使后续分解、求解更稳定。当前生产 [regularizeNdtCovariance()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/gaussian_voxel_map.cc#L175) 大致按以下顺序执行：

1. 对称化，消除数值上的轻微非对称。
2. 给对角线添加非负 jitter。
3. 若启用特征值正则化，做对称特征分解。
4. 根据最小特征值、jitter 和最大允许条件数，提高过小特征值。
5. 用修正后的特征值与原特征向量重建矩阵。

正则化不会无条件将所有非对角项清零，也不等于把所有方向都改成相同方差。

本例 jitter 为 $10^{-6}$ m²，S₀ 的特征值约为：

$$
(0.002137384406,\ 0.002521246820,\ 0.003933527825)
$$

它们已经满足本例的下限与条件数要求，因此该次正则化在数值舍入范围内等于：

$$
\operatorname{regularize}(S_0)\approx S_0+10^{-6}I_3
$$

这个简化只适用于当前数值，换一个退化分布后可能需要实际抬高特征值。

**为什么乘 10，再加 0.01I？**

乘 10 是放大观测方差，让这一匹配的噪声模型更保守。单看乘法，方差扩大 10 倍，标准差扩大 $\sqrt{10}$ 倍。

加 $0.01I_3$ 是分别给三个对角元素添加 0.01 m²：

$$
0.01I_3=
\begin{bmatrix}
0.01&0&0\\0&0.01&0\\0&0&0.01
\end{bmatrix}\ \mathrm{m}^2
$$

它不对所有九个元素都加 0.01。单独这份底噪的标准差为 $\sqrt{0.01}=0.1$ m，即 10 cm，不是 1 cm。由于还叠加其他方差，最终方向标准差通常更大。

左上元素可以完整手算：

$$
\begin{aligned}
S_{xx}
&=10(0.002490600007+0.000001)+0.01\\
&=0.034916000070\ \mathrm{m}^2.
\end{aligned}
$$

最终得到：

$$
S=
\begin{bmatrix}
0.034916000&0.000861099&0.002376864\\
0.000861099&0.033023298&-0.004055673\\
0.002376864&-0.004055673&0.048012293
\end{bmatrix}\ \mathrm{m}^2
$$

10 和 0.01 是噪声模型参数，不是由当前点坐标唯一推导出来的数学常数。对应生产 [KILO.cc 中的阶段噪声设置](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L47)，当前两个激光阶段的 NDT 均使用倍率 10、底噪 $10^{-2}$；平面约束的底噪才在两个阶段之间不同。

接下来分解 $S=LL^T$，再用 L 处理误差和雅可比。S 描述可信程度，原始残差 e 描述当前偏离多少，二者作用不同。

<a id="s25-7"></a>

### 25.7 Cholesky分解的目的与白化计算

**原提问：**

> 分解的目的是什么，为什么要分解

后续“继续”仍针对这个问题。本节将目的、分解公式和白化数值放在一起说明。截图中的分解是：

$$
S=LL^T
$$

目的在于得到一个可用于白化的下三角因子 L，方便稳定地把带方向尺度和相关性的三维误差，转换成统一尺度的误差。分解本身只是重写 S 的因子形式，尚未完成位姿修正。

**先从一维的方差与标准差理解。**

一维测量噪声方差为 v，标准差为 $\sigma=\sqrt v$。误差 e 归一化后：

$$
w=\frac e\sigma
$$

同样是 2 cm 的偏差，标准差 1 cm 时，归一化偏差为 2；标准差 10 cm 时，归一化偏差为 0.2。原始偏差相同，但相对于各自噪声水平的异常程度不同。

三维中，S 同时包含各方向方差与相关性。Cholesky 因子 L 在白化中承担类似一维标准差的作用，但不是对 S 的每个元素逐一开平方，也通常不是对称矩阵。

**为什么不能只分别除以三个标准差？**

若 S 恰好为对角阵：

$$
S=\operatorname{diag}(\sigma_x^2,\sigma_y^2,\sigma_z^2),\qquad
L=\operatorname{diag}(\sigma_x,\sigma_y,\sigma_z)
$$

白化确实退化成：

$$
w=
\begin{bmatrix}
e_x/\sigma_x\\e_y/\sigma_y\\e_z/\sigma_z
\end{bmatrix}
$$

当前例子的非对角项不为零，三个方向有相关性。仅除以各轴标准差只能统一每个分量的方差，还不能消除这些相关项。

**Cholesky 的元素怎样求出？**

令 S 的元素为 $s_{ij}$：

$$
S=
\begin{bmatrix}
s_{11}&s_{12}&s_{13}\\
s_{12}&s_{22}&s_{23}\\
s_{13}&s_{23}&s_{33}
\end{bmatrix},\qquad
L=
\begin{bmatrix}
l_{11}&0&0\\
l_{21}&l_{22}&0\\
l_{31}&l_{32}&l_{33}
\end{bmatrix}
$$

展开 $LL^T=S$，按顺序得到：

$$
\begin{aligned}
l_{11}&=\sqrt{s_{11}},\\
l_{21}&=s_{21}/l_{11},\\
l_{31}&=s_{31}/l_{11},\\
l_{22}&=\sqrt{s_{22}-l_{21}^2},\\
l_{32}&=(s_{32}-l_{31}l_{21})/l_{22},\\
l_{33}&=\sqrt{s_{33}-l_{31}^2-l_{32}^2}.
\end{aligned}
$$

正定性保证理想精确计算中这些对角根号内为正。实际程序使用 Eigen 分解并检查是否成功，而非假定任意矩阵都能这样分解。

将上一节的 S 代入，得到：

$$
L=
\begin{bmatrix}
0.186858235&0&0\\
0.004608299&0.181664695&0\\
0.012720148&-0.022647721&0.217571991
\end{bmatrix}\ \mathrm m
$$

例如 $l_{11}=\sqrt{0.034916000070}\approx0.186858235$ m；而 $l_{22}=\sqrt{s_{22}-l_{21}^2}$，一般并不直接等于 $\sqrt{s_{22}}$。这是处理相关性带来的区别。

**如何用 L 白化当前误差？**

$$
e_C=
\begin{bmatrix}-0.03\\0.02\\-0.04\end{bmatrix}\ \mathrm m,\qquad
w_C=L^{-1}e_C
$$

代码不会为了这个步骤先显式构造逆矩阵，而是解：

$$
Lw_C=e_C
$$

下三角方程可依次前向代入：

$$
\begin{aligned}
w_1&=\frac{e_x}{l_{11}},\\
w_2&=\frac{e_y-l_{21}w_1}{l_{22}},\\
w_3&=\frac{e_z-l_{31}w_1-l_{32}w_2}{l_{33}}.
\end{aligned}
$$

本例：

$$
\begin{aligned}
w_1&=\frac{-0.03}{0.186858235}\approx-0.160549520,\\
w_2&=\frac{0.02-0.004608299w_1}{0.181664695}
\approx0.114165607,\\
w_3&=\frac{-0.04-0.012720148w_1+0.022647721w_2}
{0.217571991}
\approx-0.162576973.
\end{aligned}
$$

第二、第三个白化分量使用了前面已经算出的分量，所以白化后的行可能混合原始 xyz，而不是每个轴各算各的。

交给滤波器的创新目标取相反数：

$$
z_C=-w_C=
\begin{bmatrix}
0.160549520\\-0.114165607\\0.162576973
\end{bmatrix}
$$

w 和 z 均无量纲。负号表示希望把当前几何误差往零方向修正，不改变协方差。

**为什么叫白化？**

设当前轮固定 L，原误差噪声为 $\eta$，其协方差是 S。变换后噪声 $\eta_w=L^{-1}\eta$ 满足：

$$
\begin{aligned}
\operatorname{Cov}(\eta_w)
&=L^{-1}S(L^{-1})^T\\
&=L^{-1}LL^T(L^{-1})^T\\
&=I_3.
\end{aligned}
$$

这表示噪声方向经过线性变换后方差为 1、互协方差为 0。若还假定联合高斯，互不相关进一步意味着独立；没有高斯假设时，零互协方差本身不能保证统计独立。白化也不保证当前残差恰好为零。

L 可同时用于解误差向量和六列雅可比矩阵；下三角求解避免显式求逆，便于数值稳定地反复使用同一分解。

生产 [buildNdtResidual()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/gaussian_voxel_map.cc#L413)：

```cpp
Eigen::LLT<Eigen::Matrix3d> llt(S);
if (llt.info() != Eigen::Success) continue;
const auto Ltri = llt.matrixL();
const Eigen::Vector3d r_w = Ltri.solve(r3);
```

这里实际调用的是 `matrixL().solve`，解的是下三角 L；不要误换成 `llt.solve(r3)`，后者解的是 $Sx=r3$，得到 $S^{-1}r3$，与所需白化 $L^{-1}r3$ 不同。

<a id="s25-8"></a>

### 25.8 白化后用普通平方和评价误差是什么意思

**原提问：**

> 这句话什么意思

当时选中的句子是：

> 白化后，可以直接用普通平方和评价误差。

“评价”是把三个分量合成一个非负的误差分数；“普通平方和”是逐项平方后相加：

$$
J_C=w_C^Tw_C=w_1^2+w_2^2+w_3^2
$$

这里先用 J 表示单条 NDT 观测的分数，区别于前面带下标的雅可比 $J_{nq}$。矩阵的具体含义取决于定义，不能仅按字母判断。

对当前例子：

$$
w_C\approx
\begin{bmatrix}-0.160549520\\0.114165607\\-0.162576973\end{bmatrix}
$$

使用程序未截断数值计算：

$$
\begin{aligned}
w_1^2&\approx0.025776148419,\\
w_2^2&\approx0.013033785752,\\
w_3^2&\approx0.026431272037,\\
J_C&\approx0.065241206208.
\end{aligned}
$$

用文中显示的小数计算，最后几位可能因截断而有差异。平方使正负偏差不会互相抵消；对三个方向相加后得到一个用于该条观测的标量。

**为什么不能直接忽略协方差，对米制误差求平方和？**

原始欧氏平方和为：

$$
\|e_C\|^2=(-0.03)^2+0.02^2+(-0.04)^2
=0.0029\ \mathrm{m}^2
$$

这个分数只看米制距离，没有体现噪声方向尺度和相关性。如果各方向噪声不同，相同的厘米偏移未必具有相同可信度。

例如暂不考虑相关性，x、y 两个方向的偏差都为 2 cm，但标准差分别为 1 cm、10 cm：

$$
w_x=\frac{0.02}{0.01}=2,\qquad
w_y=\frac{0.02}{0.10}=0.2
$$

它们对平方和的贡献分别为 4 和 0.04。原始偏移相同，但第一方向相对自身噪声更明显。

对当前相关的三维噪声，需要完整 L 来同时处理方向尺度与相关性。白化后的 $J_C$ 无量纲，不能直接与有 m² 单位的 0.0029 比较数值大小，也不能把 $J_C$ 当成定位误差多少米。

**普通平方和为何等价于加权误差？**

由 $w=L^{-1}e$：

$$
\begin{aligned}
w^Tw
&=(L^{-1}e)^T(L^{-1}e)\\
&=e^T(L^{-1})^TL^{-1}e\\
&=e^T(LL^T)^{-1}e\\
&=e^TS^{-1}e.
\end{aligned}
$$

$S^{-1}$ 是协方差的逆，也叫信息矩阵；$e^TS^{-1}e$ 是马氏距离的平方。这里“普通”表示不必再额外显式乘一次 $S^{-1}$，因为噪声权重已经通过白化包含在 w 中。

| 计算 | 使用的量 | 是否体现 S |
| --- | --- | --- |
| $e_x^2+e_y^2+e_z^2$ | 原始米制误差 | 未体现一般协方差 S |
| $e^TS^{-1}e$ | 原始误差加完整权重 | 已体现 |
| $w_1^2+w_2^2+w_3^2$ | 已白化的误差 | 已体现，与上一行相等 |

“S 越大，权重越小”应理解为在相同其他条件下，沿更不确定方向的偏差惩罚通常更弱。在固定的同一 S 下，J 越小表示该误差越符合所采用的噪声模型；不能随意给每个候选更大的 S，就认为其几何配准一定更好。

**这个分数在代码里用在哪里？**

代码对同一个 NDT 的三行使用同一 Cauchy 块权重：

$$
w_{\mathrm{robust}}=
\frac1{1+\|z_C\|^2/5^2}
=\frac1{1+J_C/25}
\approx0.997397144
$$

由于 $z_C=-w_C$，两者平方范数相同。这里 $w_{\mathrm{robust}}$ 是标量鲁棒权重，$w_C$ 是三维白化误差，二者不是同一个量。

对应 [assemble()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/doc/examples/inclined_planes_numeric.cpp#L253)：

```cpp
d.weight = 1. / (1. + d.z.squaredNorm() / 25.);
```

全帧求解还包含两个平面、其他点以及状态先验。固定本轮白化与鲁棒权重后，局部目标可写成：

$$
J_{\mathrm{total}}(\delta x)
=\frac12\delta x^TP^{-1}\delta x
+\frac12\sum_i
w_{\mathrm{robust},i}
\|\bar H_i\delta x-z_i\|^2
$$

这里 $\bar H_i$ 是补齐为 24 列的对应观测块。因此单个 NDT 分数减小，不保证每条平面误差、每个坐标分量都同时减小。

还要区分匹配选择与观测代价：当前生产 NDT 代码在有效候选中按点到中心的欧氏距离择近，并非在搜索阶段直接用这个 J 选中心；J 在白化后的加权求解和鲁棒权重中发挥作用。

<a id="s25-9"></a>

### 25.9 NDT雅可比怎样计算又有什么用

**原提问：**

> 这是怎么计算的，有什么用

截图背景是：

$$
G_C=
\begin{bmatrix}-R^-[b_C]_\times&I_3\end{bmatrix},\qquad
H_C=L^{-1}G_C
$$

G、H 都是 3×6。G 描述原始三维误差对六维位姿修正的导数，H 则是使用同一 L 白化后的导数。它们提供“改变位姿会怎样改变误差”的信息，创新 z 则提供“当前希望消除多少误差”的信息。

**先定义六列的含义。**

$$
\delta\xi=
\begin{bmatrix}
\delta\theta_x&\delta\theta_y&\delta\theta_z&
\delta p_x&\delta p_y&\delta p_z
\end{bmatrix}^T
$$

前三列的旋转修正表达在当前机体系，单位为 rad；后三列的位置修正表达在世界系，单位为 m。当前轮先固定地图中心 $\mu_C$、对应关系、点体坐标 $b_C$ 及白化因子 L。

**从坐标公式推导 G。**

$$
y_C=Rb_C+p,\qquad e_C=y_C-\mu_C
$$

本项目使用右扰动：

$$
R_{\mathrm{new}}=R\operatorname{Exp}(\delta\theta)
\approx R(I_3+[\delta\theta]_\times)
$$

所以：

$$
\begin{aligned}
y_C^{\mathrm{new}}
&\approx Rb_C+R[\delta\theta]_\times b_C+p+\delta p\\
&=y_C-R[b_C]_\times\delta\theta+\delta p.
\end{aligned}
$$

第二行用了 $\delta\theta\times b_C=-b_C\times\delta\theta$。中心不变时，误差的变化等于点坐标变化：

$$
\Delta e_C\approx
-R[b_C]_\times\delta\theta+\delta p
=
\begin{bmatrix}-R[b_C]_\times&I_3\end{bmatrix}\delta\xi
=G_C\delta\xi.
$$

右侧位置块为正单位阵。例如世界位置 $p_x$ 增加 1 mm，点的世界 x 坐标和误差 x 分量都增加 1 mm。

**代入 C 点得到实际 G。**

$$
b_C=
\begin{bmatrix}
0.776287896\\-1.221941774\\2.249434420
\end{bmatrix}\ \mathrm m
$$

叉乘矩阵为：

$$
[b_C]_\times=
\begin{bmatrix}
0&-2.249434420&-1.221941774\\
2.249434420&0&-0.776287896\\
1.221941774&0.776287896&0
\end{bmatrix}
$$

左乘 $-R^-$ 并拼接 $I_3$：

$$
G_C=
\begin{bmatrix}
0.405755390&2.255330628&1.085117080&1&0&0\\
-2.083737585&0.418596967&0.946496314&0&1&0\\
-1.430558335&-0.633118036&0.149767311&0&0&1
\end{bmatrix}
$$

例如第一行第一列，取 $[b_C]_\times$ 的第一列与 $-R^-$ 的第一行相乘：

$$
\begin{aligned}
G_{C,11}
={}&-\left[
0.986777634(0)
-0.155441986(2.249434420)\right.\\
&\left.\hspace{1.5em}-0.045909582(1.221941774)
\right]\\
\approx{}&0.405755390.
\end{aligned}
$$

其余旋转项都按同样的矩阵乘法规则计算。

只给旋转 x 一个 $0.001$ rad 的小修正时：

$$
\delta\xi=
\begin{bmatrix}0.001&0&0&0&0&0\end{bmatrix}^T
$$

$$
\Delta e_C\approx G_C^{(1)}(0.001)=
\begin{bmatrix}
0.000405755\\-0.002083738\\-0.001430558
\end{bmatrix}\ \mathrm m
$$

这里 $G_C^{(1)}$ 表示按数学从 1 开始编号的第一列；C++ 从 0 开始编号。这个例子说明：一次绕机体 x 轴的小转动，可以同时改变世界坐标 xyz 三个分量。

**为什么误差和雅可比必须一起白化？**

希望小修正使误差接近零：

$$
e_C+G_C\delta\xi\approx0
$$

两边同时左乘 $L^{-1}$：

$$
L^{-1}G_C\delta\xi\approx-L^{-1}e_C
$$

定义 $H_C=L^{-1}G_C$、$z_C=-L^{-1}e_C$，便得到：

$$
H_C\delta\xi\approx z_C.
$$

只白化右侧创新、保持左侧 G 不变，会破坏原来线性关系的尺度。H 是白化几何误差的导数，z 是其反号目标；不要又把 H 整体取反一次。

**对每列解三角方程究竟怎样算？**

$H_C=L^{-1}G_C$ 等价于：

$$
LH_C=G_C
$$

令第 j 列为 $h^{(j)}$ 和 $g^{(j)}$，每次解 $Lh^{(j)}=g^{(j)}$。G 有六列，相当于对同一个 L 解六个不同右端向量。

以第一列为例：

$$
\begin{aligned}
0.186858235h_1&=0.405755390,\\
0.004608299h_1+0.181664695h_2&=-2.083737585,\\
0.012720148h_1-0.022647721h_2
+0.217571991h_3&=-1.430558335.
\end{aligned}
$$

按顺序：

$$
\begin{aligned}
h_1&=\frac{0.405755390}{0.186858235}
\approx2.171461107,\\
h_2&=\frac{-2.083737585-0.004608299h_1}{0.181664695}
\approx-11.525323213,\\
h_3&=\frac{-1.430558335-0.012720148h_1+0.022647721h_2}
{0.217571991}
\approx-7.901761324.
\end{aligned}
$$

其余五列同理，得到：

$$
H_C=
\begin{bmatrix}
2.171461107&12.069741670&5.807167551&5.351650672&0&0\\
-11.525323213&1.998054680&5.062817253&-0.135755624&5.504646899&0\\
-7.901761324&-3.407587280&0.875850574&-0.327010579&0.572995196&4.596179849
\end{bmatrix}
$$

矩阵求解可以同时处理全部六列，不要求代码真的写六次循环。H 的三行是白化后的误差分量，可能混合原始 xyz，不能把它们一律理解成未经变换的纯 x、y、z 距离。

**这三行最终怎样参与位姿修正？**

将 A、B 两个平面各一行，与 NDT 三行上下堆叠：

$$
H=
\begin{bmatrix}
H_A\\H_B\\H_C
\end{bmatrix}\in\mathbb R^{5\times6},\qquad
z=
\begin{bmatrix}z_A\\z_B\\z_C\end{bmatrix}\in\mathbb R^5.
$$

随后补齐完整状态列 $\bar H=[H,0_{5\times18}]$，结合完整 24×24 先验 P 与鲁棒观测协方差 V 求增益：

$$
K=P\bar H^T(\bar HP\bar H^T+V)^{-1},\qquad
\widehat{\delta x}=Kz.
$$

从 $\widehat{\delta x}$ 取旋转和位置块注入：

$$
R^+=R^-\operatorname{Exp}(\widehat{\delta\theta}),\qquad
p^+=p^-+\widehat{\delta p}.
$$

当前例子第一阶段算出：

$$
\widehat{\delta p}^{(1)}
\approx
\begin{bmatrix}
0.020958613\\0.001835913\\0.008035681
\end{bmatrix}\ \mathrm m
$$

这已经是状态修正量；G、H 的系数本身则是局部导数，不能直接作为位移。后续还要经过第二阶段，最终再对相邻帧位置作差，才得到整帧位移。

单个 NDT 的三行不能独立确定六维位姿；本例合计五行观测也至多秩 5。唯一有限修正还依赖先验，不能因为 H 有六列就认为六个方向都被激光独立观测到了。

源码对应 [buildNdtResidual()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/gaussian_voxel_map.cc#L413) 中的 `H3`、`H_w`，教学代码对应 [assemble()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/doc/examples/inclined_planes_numeric.cpp#L253)：

```cpp
jacobians[2].leftCols<3>() = -state.rot * skew(body[2]);
jacobians[2].rightCols<3>() = Mat3::Identity();
d.raw_h = jacobians[2];
d.z = -d.lower.triangularView<Eigen::Lower>().solve(d.error);
d.h = d.lower.triangularView<Eigen::Lower>().solve(d.raw_h);
obs.pt_h.bottomRows<3>() = d.h;
obs.pt_z.tail<3>() = d.z;
```

其中上面的两条 `jacobians[2]` 赋值展示循环在 C 点上的结果，完整源代码用 `i` 循环统一计算三个点。

<a id="s25-10"></a>

### 25.10 把最近九个问题串成一次计算

按以下顺序阅读，坐标、误差、协方差和雅可比就能对应起来：

| 步骤 | 输入与计算 | 输出及含义 | 对应提问 |
| --- | --- | --- | --- |
| 1 | 输入原始 $s_C=(0.8,-1.2,2.2)^T$ | 雷达系测量点 | 25.4 |
| 2 | $b_C=R_es_C+t_{IL}$，$y_C^-=R^-b_C+p^-$ | IMU 系点与世界预测点 | 25.4 |
| 3 | 平面用 $D_i=y_i^--q_i$，NDT 用 $e_C=y_C^--\mu_C$ | 向量差；平面还需沿法向投影成标量距离 | 25.1、25.3 |
| 4 | 平面参数及当前点协方差传播 | 标量 $v_{\mathrm{plane}},v_{\mathrm{point}}$ | 25.2 |
| 5 | 读取历史 C、$\bar\Sigma$，传播当前点协方差 | 明确各个 3×3 矩阵统计的对象 | 25.5 |
| 6 | 合并 S₀，正则化、乘倍率、加底噪得到 S | NDT 三维观测协方差 | 25.6 |
| 7 | 分解 $S=LL^T$，解 $Lw_C=e_C$ | 白化误差 $w_C$ 与创新 $z_C=-w_C$ | 25.7 |
| 8 | $J_C=w_C^Tw_C=e_C^TS^{-1}e_C$ | 归一化的平方误差分数，可用于鲁棒权重 | 25.8 |
| 9 | 求 $G_C=[-R[b_C]_\times,I_3]$，解 $LH_C=G_C$ | 三行白化雅可比，描述如何通过位姿改变误差 | 25.9 |
| 10 | 与两个平面堆叠，结合先验求增量并注入 | 当前位姿修正；完成两阶段后再算相邻帧位移 | 第 17～20 节 |

这条链中，原始点、地图中心、协方差输入的来源不同；白化改变误差的表达和尺度，不改变原始测量，也不直接产生新的位置。只有结合 H、z、先验和权重的状态更新，才得到本次位姿修正。

**四个容易反复混淆的判断题。**

| 判断 | 答案与理由 |
| --- | --- |
| 误差写成 −0.03，就说明程序只计算到厘米精度？ | 不成立；本例是整厘米教学偏移，内部 double 并未强制舍入到两位。 |
| C 和平均点噪声都是 3×3，就可以任选一个？ | 不成立；两者统计对象不同，当前代码同时使用它们。 |
| 分解得到 L 后就已经算出位姿了？ | 不成立；L 先用于误差和雅可比白化，之后还需求解滤波修正。 |
| 把误差白化后，只需要保存 z，不需要 H？ | 不成立；z 给目标变化，H 给位姿变化对误差的影响，两者缺一不可。 |

本章新增数值采用同一个 [C++ 例子](examples/inclined_planes_numeric.cpp) 和 [参考 JSON](examples/inclined_planes_result.json)。核对关系包括坐标变换、平面方差、$LL^T=S$、$Lz_C=-e_C$、$LH_C=G_C$ 以及 $w_C^Tw_C=e_C^TS^{-1}e_C$；计算时保留原始精度，展示时再截断小数。

<a id="s26"></a>

## 26 新息与卡尔曼更新的八个追问

本章收录 2026 年 12 月 2 日的 8 个技术追问，继续使用 A、B 两个平面匹配与 C 一个 NDT 匹配的数值例子。本文中的“新息”和前文使用的“创新”指同一个量。先从预测位姿和地图算出几何误差，再将误差和雅可比白化，最后结合先验与鲁棒权重求状态修正。

| 原提问 | 对应详解 |
| --- | --- |
| 为什么要将Vi这样处理 | [26.1 从鲁棒权重构造等效协方差](#s26-1) |
| 这两个是什么公式 | [26.2 新息协方差与卡尔曼增益](#s26-2) |
| 现在的新息是怎么计算的 | [26.3 本例五维新息的计算式](#s26-3) |
| 不是，就是我想知道，前面经过了哪些步骤，为什么能计算出新息 | [26.4 从原始点到五维新息的完整过程](#s26-4) |
| 这是什么意思 | [26.5 五个新息怎样得到六个修正](#s26-5) |
| 这里的s是什么 | [26.6 S 描述哪一种不确定性](#s26-6) |
| p本来是不是协方差，为什么还要运算 | [26.7 从状态协方差得到观测协方差](#s26-7) |
| h描述的是状态的变化影响观测的变化吗 | [26.8 H 的局部变化关系与正负号](#s26-8) |

<a id="s26-1"></a>

### 26.1 为什么要将Vi这样处理

**原提问：**

> 为什么要将Vi这样处理

截图中的公式为：

$$
w_i=\frac{1}{1+\|z_i\|^2/c_i^2},\qquad
\widetilde w_i=\max(w_i,10^{-6}),\qquad
V_i=\frac{1}{\widetilde w_i}I.
$$

$z_i$ 是当前匹配块的白化新息：平面块是一个数，NDT 块是三个数。$c_i$ 是 Cauchy 鲁棒核的阈值；本教学例子平面用 3，NDT 用 5，生产程序通过配置读取。这里的 $c_i$ 与第 13.4、25.2 节用于构造平面参数协方差的 $c_A,c_B$ 含义不同。

白化已将原始点噪声、地图噪声等纳入误差和 H 的尺度。因此，在白化空间中先以单位矩阵为基础观测协方差，再由鲁棒核放大它。白化新息越大，权重越小，等效协方差越大，匹配对更新的影响就越弱。

取倒数是为了与滤波或最小二乘中的逆协方差权重一致。固定当前权重，令 $u_i=H_i\delta\xi-z_i$ 为本次线性求解的误差，则：

$$
u_i^TV_i^{-1}u_i
=\widetilde w_i\|u_i\|^2.
$$

例如 $w_i=1$ 时 $V_i=I$；$w_i=0.1$ 时 $V_i=10I$，逆协方差权重为 $0.1I$。若直接使用 $w_iI$ 作为协方差，小权重反而会得到大的逆协方差权重，背离降低异常匹配影响的目的。

`max` 给权重设置数值下限，使每个对角元素满足 $1\leq(V_i)_{jj}\leq10^6$，避免取倒数产生过大的数值。它也表示最低权重被保留为 $10^{-6}$，并未将该匹配完全剔除。NDT 三个白化分量共用由 $\|z_C\|^2$ 得到的一个权重，因此整个三维匹配一起降权。

本例组装结果为：

$$
V=\operatorname{diag}(1.014081324,\ 1.007770427,\
1.002609648,\ 1.002609648,\ 1.002609648).
$$

源码对应 [robustVarianceScale()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L37) 以及同文件第一阶段组装 `pt_R` 的循环。`pt_R` 保存 V 的对角线；这里的 R 命名不表示三维旋转矩阵。

<a id="s26-2"></a>

### 26.2 这两个是什么公式

**原提问：**

> 这两个是什么公式

截图中的两式属于卡尔曼滤波的观测更新：

$$
S_{\mathrm{update}}=\bar HP^-\bar H^T+V,
\qquad
K=P^-\bar H^TS_{\mathrm{update}}^{-1}.
$$

第一式计算本次线性化采用的等效新息协方差，第二式计算卡尔曼增益。增益随后把已经算好的新息转成状态修正：

$$
\widehat{\delta x}=Kz.
$$

| 符号 | 本例尺寸 | 含义 |
| --- | --- | --- |
| $z=\texttt{pt\_z}$ | 5×1 | 两个平面新息与一个三维 NDT 新息 |
| $H=\texttt{pt\_h}$ | 5×6 | 白化几何误差对旋转和平移扰动的导数 |
| $\bar H=[H,0_{5\times18}]$ | 5×24 | 对完整误差状态的观测矩阵 |
| $P^-$ | 24×24 | 更新前完整状态估计误差的协方差 |
| $V$ | 5×5 | 白化空间中经鲁棒核调整的等效观测噪声协方差 |
| $S_{\mathrm{update}}$ | 5×5 | 新息协方差 |
| $K$ | 24×5 | 将五维新息映射为完整状态修正的增益 |

$P^-$ 的上标减号表示本次更新前的预测值；$S_{\mathrm{update}}^{-1}$ 的上标 −1 表示逆矩阵。代码可通过求解线性方程实现乘逆矩阵的效果，无需显式构造逆矩阵。

H 补零表示激光几何误差在本次模型中只直接依赖位姿六维。完整 P 的非对角块仍可能让速度、角速度等状态通过相关性得到修正。教学程序对应 [pointGain()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/doc/examples/inclined_planes_numeric.cpp#L316)。

<a id="s26-3"></a>

### 26.3 现在的新息是怎么计算的

**原提问：**

> 现在的新息是怎么计算的

一般观测模型写作“实际观测减预测观测”。本例把“点应满足地图几何关系”写成零目标，因此用当前几何误差的反号，并同时做白化：

$$
z_A=-\frac{n_A^T(y_A^--q_A)}{\sigma_A},\qquad
z_B=-\frac{n_B^T(y_B^--q_B)}{\sigma_B},\qquad
z_C=-L^{-1}(y_C^--\mu_C).
$$

$y_i^-$ 是按当前预测位姿算出的世界点，$q_i$ 是地图平面中心，$n_i$ 是单位法向，$\mu_C$ 是 NDT 分布均值。平面标准差为 $\sigma_i$；NDT 白化因子 L 满足 $S_{\mathrm{NDT}}=LL^T$。

组装得到：

$$
z=\begin{bmatrix}z_A\\z_B\\z_C\end{bmatrix}
=\begin{bmatrix}
0.355994264\\
-0.264450076\\
0.160549520\\
-0.114165607\\
0.162576973
\end{bmatrix}.
$$

这些数已经白化，是无量纲的新息，不是原始点坐标或未经缩放的米制误差。`pt_z` 组装完成时，新息就已经算好；后面的 S 和 K 决定如何利用它更新状态。

不能在这里再减一次 $Hx^-$。本例 H 的六列对应局部位姿扰动，且旋转采用小旋转参数；H 并不是把绝对状态直接转换成绝对观测的线性函数。

<a id="s26-4"></a>

### 26.4 前面经过哪些步骤才能计算出新息

**原提问：**

> 不是，就是我想知道，前面经过了哪些步骤，为什么能计算出新息

**第一步，预测到本次激光点所在的时刻。** 从上一状态及协方差出发，根据 IMU 和运动模型推进，得到本次的 $R^-,p^-,P^-$。第一阶段按点的时间桶推进；本节的数值对应贯穿例子的第一次线性化。

**第二步，将测量点变换到世界坐标系。** 已知雷达点 $s_i$ 和外参，先算 IMU 系点，再用预测位姿计算世界点：

$$
b_i=R_es_i+t_{IL},\qquad
y_i^-=R^-b_i+p^-.
$$

这一步提供“按当前预测位姿，这个点会落在哪里”。例如 C 点从原始 $s_C=(0.8,-1.2,2.2)^T$ m 变为：

$$
y_C^-\approx(1.132693997,-1.450105599,2.554706438)^T\ \mathrm m.
$$

**第三步，在历史地图中匹配平面或 NDT 分布，并检查有效性。** A、B 使用地图给出的 $(n_i,q_i,\Sigma_{nq,i})$；C 使用分布均值、分布协方差和历史点平均测量噪声。它们来自历史地图，不是利用当前点临时设定一个零误差目标。平面匹配检查距离与不确定性门限，NDT 检查分布点数和距离等条件，保留有效匹配。

**第四步，计算预测点与地图之间的原始几何误差。**

$$
\begin{aligned}
e_A&=n_A^T(y_A^--q_A)=-0.04\ \mathrm m,\\
e_B&=n_B^T(y_B^--q_B)=+0.03\ \mathrm m,\\
e_C&=y_C^--\mu_C=(-0.03,0.02,-0.04)^T\ \mathrm m.
\end{aligned}
$$

平面误差是沿法向投影得到的一个有符号距离；NDT 误差是点与分布中心的三维差值。

**第五步，根据噪声模型确定白化尺度。** 平面将地图参数不确定性、当前点测量不确定性及第一阶段底噪合成方差；NDT 将分布协方差、历史点平均测量噪声、当前点测量协方差合成并正则化，再作 Cholesky 分解。本例：

$$
\sigma_A\approx0.112361361\ \mathrm m,\qquad
\sigma_B\approx0.113442962\ \mathrm m,
$$

$$
L\approx\begin{bmatrix}
0.186858235&0&0\\
0.004608299&0.181664695&0\\
0.012720148&-0.022647721&0.217571991
\end{bmatrix}.
$$

**第六步，将原始误差取反并白化。** 平面计算 $z_i=-e_i/\sigma_i$，NDT 解 $Lz_C=-e_C$。例如：

$$
z_A=-\frac{-0.04}{0.112361361}\approx0.355994264,
\qquad
z_B=-\frac{0.03}{0.113442962}\approx-0.264450076.
$$

NDT 用前向代入：

$$
\begin{aligned}
0.186858235z_{C,1}&=0.03,\\
0.004608299z_{C,1}+0.181664695z_{C,2}&=-0.02,\\
0.012720148z_{C,1}-0.022647721z_{C,2}
+0.217571991z_{C,3}&=0.04.
\end{aligned}
$$

这样就得到第 26.3 节中的五个新息。H 由同一个几何模型求导并使用相同白化尺度；随后根据这些新息计算鲁棒权重并组装 V，最后才计算 S 和 K。

**为什么不需要知道真实位姿，也能计算新息？** 当前预测位姿已经能产生预测世界点，测量点和历史地图已经提供可比较的几何关系，两者就足以算出不一致程度。新息包含预测偏差、测量噪声和地图误差，不能把它直接当作真实位姿误差。

源码对应 [平面误差及白化](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/gaussian_voxel_map.cc#L350)、[buildNdtResidual()](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/gaussian_voxel_map.cc#L413) 和 [五行观测组装](/home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/legkilo/src/core/slam/frontend/KILO.cc#L632)。完整输入与演算也可回查第 19.2～19.7 节。

<a id="s26-5"></a>

### 26.5 五个新息怎样得到六个修正

**原提问：**

> 这是什么意思

截图对应“五个创新如何变成六个修正”，给出了 $\widehat{\delta x}=Kz$ 的逐项计算。本例完整 K 为 24×5；取前六行构成 $K_{\mathrm{pose}}$，得到：

$$
\begin{bmatrix}\widehat{\delta\theta}\\\widehat{\delta p}\end{bmatrix}
=K_{\mathrm{pose}}z,
\qquad
(6\times1)=(6\times5)(5\times1).
$$

每一行都与同一个五维新息作点积。前三行算小旋转，后三行算世界系位置修正；一条几何误差可以同时受到多个旋转和平移分量影响，因此同一个新息可以参与多个状态分量的修正。

例如第 4 行对应位置 x：

$$
\begin{aligned}
\widehat{\delta p_x}={}&0.020388921(0.355994264)
-0.031807164(-0.264450076)\\
&+0.030286842(0.160549520)
-0.002276643(-0.114165607)\\
&+0.001023604(0.162576973)
\approx0.020958613\ \mathrm m.
\end{aligned}
$$

这表示沿世界 x 正方向修正约 2.10 cm。全部六项为：

$$
\widehat{\delta\theta}^{(1)}\approx
\begin{bmatrix}0.000025136\\-0.000595119\\0.000215011\end{bmatrix}\ \mathrm{rad},
\qquad
\widehat{\delta p}^{(1)}\approx
\begin{bmatrix}0.020958613\\0.001835913\\0.008035681\end{bmatrix}\ \mathrm m.
$$

它们是本次更新的改变量，按本项目右扰动约定注入：

$$
R^+=R^-\operatorname{Exp}(\widehat{\delta\theta}),\qquad
p^+=p^-+\widehat{\delta p}.
$$

小旋转的三个分量不能直接当作欧拉角增量相加；本次位置修正也不等于整帧总位移。

5×6 的 H 秩至多为 5。六个修正分量都非零，不表示六个自由度都被这五个观测独立确定。滤波器结合了先验 P；若某个方向满足 $H\delta\xi=0$，本次几何观测对该方向没有直接约束。其他状态能否被修正，还取决于完整 P 中的互协方差。相关数值和秩分析见第 19.8、19.11 节。

<a id="s26-6"></a>

### 26.6 这里的S是什么

**原提问：**

> 这里的s是什么

截图中的 $S_{\mathrm{update}}$ 是新息协方差。z 给出本次算出的五个误差数值；S 给出滤波模型对这些误差的不确定性和相关性的估计。S 由预测协方差和观测噪声推算，不能只拿本次 z 的每项平方来替代。

$$
S_{\mathrm{update}}=\bar HP^-\bar H^T+V.
$$

其中，$\bar HP^-\bar H^T$ 是预测状态的不确定性传递到白化观测空间的结果，V 是同一空间内的等效观测噪声。常用推导假设本次状态预测误差与观测噪声互不相关；本项目通过白化和数据相关的鲁棒权重构造本次求解采用的等效 V。

S 的对角元素是各新息分量的方差，非对角元素是不同分量的协方差。本例 S 是 5×5；即使 V 为对角矩阵，同一位姿误差会共同影响多个观测，$\bar HP^-\bar H^T$ 仍可带来非零的非对角项。第 19.8.1 节给出了完整数值矩阵。

**前面 NDT 白化也用了字母 S，怎样区分？**

| 本章记法 | 尺寸 | 用途 |
| --- | --- | --- |
| $S_{\mathrm{NDT}}$ | 3×3 | 单个 NDT 匹配在白化前的几何误差协方差，用于 $S_{\mathrm{NDT}}=LL^T$ |
| $V$ | 5×5 | 所有匹配白化后，经鲁棒核调整的等效观测噪声协方差 |
| $S_{\mathrm{update}}$ | 5×5 | 合并状态预测不确定性和等效观测噪声，供卡尔曼增益使用 |

第 15、19.6、25.6 节的 NDT 协方差在原公式中简写为 S；本章加上 NDT 下标以避免与更新公式中的 S 混淆。

<a id="s26-7"></a>

### 26.7 P本来就是协方差为什么还要运算

**原提问：**

> p本来是不是协方差，为什么还要运算

P 确实是协方差，但它描述完整状态估计误差。S 描述五维新息的不确定性。状态和观测对应不同变量，协方差需要通过观测模型传播。

令完整状态估计误差为 $\epsilon_x$，其协方差为 $P^-$。在当前线性化点附近，预测观测误差满足：

$$
\epsilon_h\approx\bar H\epsilon_x.
$$

因此：

$$
\begin{aligned}
\operatorname{Cov}(\epsilon_h)
&\approx\operatorname{Cov}(\bar H\epsilon_x)\\
&=\bar H\operatorname{Cov}(\epsilon_x)\bar H^T\\
&=\bar HP^-\bar H^T.
\end{aligned}
$$

**为什么左右都乘 H？** 协方差涉及误差与误差转置的乘积。将误差替换为 $\bar H\epsilon_x$ 后：

$$
(\bar H\epsilon_x)(\bar H\epsilon_x)^T
=\bar H(\epsilon_x\epsilon_x^T)\bar H^T.
$$

若误差均值不为零，对中心化误差使用同样推导即可。

用一个仅作说明的一维例子：若预测观测 $h(x)=2x$，状态方差为 1，则预测观测的方差为 $2\times1\times2=4$。误差放大两倍，方差就放大四倍。若观测噪声方差另为 0.25，新息方差便是 $4+0.25=4.25$。

本项目中，这次变换也将 24×24 的状态协方差变为 5×5 的观测协方差，再加 V 得到 S。只有在直接观测全部状态、观测矩阵为单位矩阵等特殊条件下，才会简化为 $S=P^-+V$。

<a id="s26-8"></a>

### 26.8 H描述状态变化怎样影响观测变化吗

**原提问：**

> h描述的是状态的变化影响观测的变化吗

是的，准确说是“状态的小变化怎样影响预测观测”。一般观测函数记为小写 $h(x)$，其雅可比记为大写 H：

$$
h(x+\delta x)\approx h(x)+H\delta x,
\qquad
H_{ij}=\frac{\partial h_i}{\partial x_j}.
$$

在位姿包含旋转的本项目中，用局部扰动 $\delta\xi=(\delta\theta^T,\delta p^T)^T$ 替代对绝对旋转直接相加。**截图中的 H 具体是白化几何误差对这个局部扰动的导数。** 为看清符号，定义当前白化几何误差：

$$
\eta(x)=\begin{bmatrix}
e_A(x)/\sigma_A\\
e_B(x)/\sigma_B\\
L^{-1}e_C(x)
\end{bmatrix},\qquad z=-\eta(x).
$$

在本次求导中，固定匹配对应、平面参数及白化尺度，则：

$$
\eta(x\boxplus\delta\xi)\approx\eta(x)+H\delta\xi.
$$

$\boxplus$ 表示第 26.5 节的局部位姿注入。希望更新后的几何误差接近零，就得到：

$$
\eta(x)+H\delta\xi\approx0
\quad\Longrightarrow\quad
H\delta\xi\approx-\eta(x)=z.
$$

这解释了为什么代码中的 H 与 z 应这样配对：H 给出预测几何误差的变化率，z 给出希望抵消的误差。若重新计算新息，且仍固定上述对应关系和尺度，其变化满足 $\Delta z\approx-H\delta\xi$；因此不能把这里的 H 直接称为“z 本身的导数”而忽略负号。

对于本例 5×6 的 H，第 i 行对应第 i 个白化几何分量，第 j 列对应第 j 个位姿扰动。NDT 白化会混合原始 xyz，后三行表示三个白化分量。某个元素为零，表示该局部一阶项为零，不能据此断言任意大小的状态变化都没有影响。

这也与协方差传播相连：状态小误差经 $\bar H$ 传递到预测观测，协方差便相应变成 $\bar HP^-\bar H^T$。进入第二阶段下一轮迭代时，点的位置、匹配、白化尺度、H 和 z 都可能重新计算，线性关系只适用于当前线性化附近。

<a id="s26-9"></a>

### 26.9 按实际计算顺序回查八个问题

| 计算顺序 | 已知输入与操作 | 得到的量 |
| --- | --- | --- |
| 1 | 上一状态、IMU 与运动模型推进 | 预测位姿和先验协方差 $R^-,p^-,P^-$ |
| 2 | 雷达点经外参和预测位姿变换 | 世界预测点 $y_i^-$ |
| 3 | 查询历史地图并通过匹配门限 | 平面或 NDT 的参数与不确定性 |
| 4 | 点到面投影、点减分布均值 | 原始几何误差 $e_A,e_B,e_C$ |
| 5 | 根据噪声求 $\sigma_A,\sigma_B,L$，误差取反并白化 | 五维新息 $z$ |
| 6 | 几何模型对位姿求导，使用相同尺度白化 | 五行六列 H，再补零得到 $\bar H$ |
| 7 | 从当前白化新息计算 Cauchy 权重并取倒数 | 等效协方差 V |
| 8 | 计算 $\bar HP^-\bar H^T+V$ | 新息协方差 $S_{\mathrm{update}}$ |
| 9 | 结合先验、观测矩阵和 S 求增益 | K |
| 10 | 计算 $Kz$ 并按状态定义注入 | 本次状态修正与更新后状态 |

误差与雅可比可以在同一函数中同时构造，表中的第 5、6 步用于区分两者作用。整个过程可以概括为：先由预测点与地图算出“偏了多少”，再用 H、P、V 决定“应该怎样改、改多少”。

**学习检查。**

1. `pt_z` 已经保存白化新息后，还要不要再减一次 $Hx^-$？不需要。
2. H 是谁的导数？是当前白化几何误差对局部位姿扰动的导数；新息为其反号。
3. P 已是协方差，为什么还要乘 H？因为要把状态的不确定性传递到预测观测。
4. V 为什么随权重减小而变大？因为更新使用逆协方差作为信息权重。
5. 五维新息能产生六项非零修正，就证明六自由度都被独立观测了吗？不能，观测矩阵仍至多秩 5，修正结合了先验。

本章数值沿用 [三点教学程序](examples/inclined_planes_numeric.cpp) 与 [参考结果](examples/inclined_planes_result.json)，对应其第一阶段的 `z`、`variances`、`innovation_cov`、`gain`、`delta`。状态注入之后的整帧位移，继续按第 20 节计算。
