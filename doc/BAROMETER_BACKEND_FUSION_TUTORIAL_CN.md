# 气压高度计融合进后端位姿图：从零开始的学习教程

> 本文讲解提交 `5ec9900 feat: 将高度计消息加入到后端优化` 的完整实现，面向刚接触 SLAM 后端优化的读者。
> 阅读顺序按"为什么要做 → 传感器本身 → 数学模型 → 公式推导 → 代码实现 → 验证与调参"展开。
> 源码路径均相对于 `src/kilo-map/`。简明版的集成说明见 [`BAROMETER_INTEGRATION_CN.md`](./BAROMETER_INTEGRATION_CN.md)，
> 后端整体结构见 [`BACKEND_LEARNING_GUIDE_CN.md`](./BACKEND_LEARNING_GUIDE_CN.md)。

---

## 目录

1. 问题背景：为什么需要高度计
2. 预备知识：位姿图、残差和最小二乘
3. 传感器认识：气压高度是怎么来的、误差在哪
4. 坐标系与符号约定
5. 观测模型推导
6. 偏置随机游走模型推导
7. 时间关联与噪声膨胀推导
8. 从概率到代价函数：为什么除以 $\sigma$
9. 鲁棒核与粗差门限
10. 雅可比推导（理解 AutoDiff 在算什么）
11. 实现总流程
12. 代码逐层精读
13. 一个可以手算的完整例子
14. 线程与数据安全
15. 配置、运行与调参
16. 结果检查与常见问题
17. 设计取舍与局限
18. 练习题

---

## 1. 问题背景：为什么需要高度计

激光惯性里程计（LIO）在水平方向通常有墙面、柱子等丰富约束，但在竖直方向容易出问题：

- **长走廊、空旷场地**：地面和天花板是仅有的竖直约束，点云匹配在 z 方向几乎"滑动"；
- **楼梯、坡道**：竖直运动和俯仰角耦合，小的角度误差会累积成高度误差；
- **长时间运行**：误差随距离累积，即使每米只漂 1 mm，1 km 后也有 1 m。

结果就是地图出现"楼层错层"或"地面倾斜"。气压高度计直接测量竖直方向，
虽然它自己也会慢漂，但其误差特性与激光完全不同，两者互补。

本次实现的目标：**把气压高度作为额外约束加入后端子地图位姿图，让优化器在激光和气压之间按可信度折中。**

---

## 2. 预备知识：位姿图、残差和最小二乘

如果你已熟悉位姿图优化，可跳过本节。

### 2.1 后端的位姿图长什么样

kilo-map 后端把连续若干关键帧打包成一个**子地图**（submap），每个子地图在图里是一个**节点**，
节点变量是子地图原点在世界系的位姿 $T_{WS}=(R_{WS}, t_{WS})$。节点之间有**边**：

- **里程计边**：前端给出相邻子地图的相对位姿，作为测量；
- **回环边**：识别出回到旧地方时，ICP 给出的相对位姿。

```mermaid
flowchart LR
    S0((S0 固定)) -- 里程计边 --- S1((S1))
    S1 -- 里程计边 --- S2((S2))
    S2 -- 里程计边 --- S3((S3))
    S0 -. 跨一节点里程计边 .- S2
    S1 -. 跨一节点里程计边 .- S3
```

本次新增的是两类"新边"：

- **高度因子**：连接一个子地图位姿节点 $S_k$ 和它的偏置变量 $b_k$。从因子图的角度看它是二元因子；
  但对位姿图来说，它只涉及**一个位姿节点**，相当于位姿的"一元边"（绝对约束）；
- **偏置随机游走因子**：连接相邻两个偏置变量。

一元边和二元边的区别是理解本次改动的关键：

- 里程计边、回环边的残差形如 $T_{WS_i}^{-1}T_{WS_j}$ 与测量的差，只约束两个节点的**相对**位姿。
  把所有节点同时抬高 1 m，残差不变，所以它们无法纠正累积的整体漂移，只能靠固定首节点来确定绝对位置。
- 高度因子的残差只含一个位姿 $T_{WS_k}$，直接比较它在世界系的高度与外部测量。
  把节点抬高 1 m，残差就会变化，因此它能把每个节点**单独**拉回正确高度，这就是它能抑制竖直漂移的原因。
- 它只约束高度（z）这一个方向，不约束 x、y 和偏航角，所以是"部分"绝对约束，类似 GPS 因子，但只有一维。

```mermaid
flowchart LR
    S0((S0)) --- S1((S1)) --- S2((S2))
    S0 --- H0[高度因子0]
    S1 --- H1[高度因子1]
    S2 --- H2[高度因子2]
    H0 --- B0((b0 固定=0))
    H1 --- B1((b1))
    H2 --- B2((b2))
    B0 -- 随机游走 --- B1
    B1 -- 随机游走 --- B2
```

### 2.2 残差和最小二乘

每条边描述"预测值应等于测量值"。二者之差叫**残差** $r$。
优化器（这里是 Ceres）调整所有变量 $x$，使全部残差的加权平方和最小：

$$
x^{\star} = \arg\min_x \sum_i \rho\left(r_i(x)^2\right)
$$

其中 $\rho$ 是鲁棒核（第 9 节讲）。只要把新的传感器写成"一个残差函数"，就能加进同一个问题里一起优化，
这正是因子图易于扩展的原因。

---

## 3. 传感器认识：气压高度是怎么来的、误差在哪

### 3.1 气压与高度的关系

大气压随高度增加而下降。标准大气模型下，模块内部通常用如下公式把气压 $p$ 换算成高度：

$$
h = \frac{T_0}{L}\left[1-\left(\frac{p}{p_0}\right)^{\frac{R L}{g M}}\right] \approx 44330\left[1-\left(\frac{p}{p_0}\right)^{1/5.255}\right]\,\mathrm{m}
$$

其中 $p_0$ 是参考气压，$T_0$ 是参考温度，$L$ 是温度递减率，$R$、$g$、$M$ 分别是气体常数、重力加速度、空气摩尔质量。

### 3.2 灵敏度：1 Pa 对应多少米

在海平面附近对静力学方程 $\mathrm{d}p = -\rho_{air} g\,\mathrm{d}h$ 变形，并代入理想气体 $\rho_{air} = \frac{pM}{RT}$：

$$
\frac{\mathrm{d}h}{\mathrm{d}p} = -\frac{RT}{gMp} \approx -\frac{8.314\times 288}{9.81\times 0.029\times 101325}\,\mathrm{m/Pa} \approx -0.083\,\mathrm{m/Pa}
$$

也就是 **1 Pa ≈ 8.3 cm，1 hPa ≈ 8.3 m**。这个数字解释了气压计的两个关键特性：

- **相对高度很灵敏**：短时间内上下一层楼（约 3 m，约 36 Pa）很容易测出来；
- **绝对高度会慢漂**：天气变化一天可以让气压变化几 hPa，相当于高度"漂"几十米；
  空调、开关门、风也会引起瞬时扰动。

### 3.3 由此得到的误差模型

把模块输出高度 $h_k$ 写成：

$$
h_k = h^{true}_k + d + b(t_k) + n_k
$$

| 项 | 含义 | 处理方法 |
| --- | --- | --- |
| $h^{true}_k$ | 传感器在建图世界系中的真实高度 | 由位姿图节点预测 |
| $d$ | 模块零点与建图坐标系零点的常数差 | 第一次观测时确定（第 5.4 节） |
| $b(t)$ | 随时间缓慢变化的偏置（天气、温度） | 作为优化变量，随机游走建模（第 6 节） |
| $n_k$ | 白噪声 | 用 $\sigma_h$ 描述（第 7、8 节） |

**这一行公式是整套实现的出发点。** 后面所有推导都是在回答：如何从位姿图变量预测 $h^{true}_k$，
以及如何描述 $b$ 和 $n$。

---

## 4. 坐标系与符号约定

| 符号 | 含义 |
| --- | --- |
| $W$ | 世界系（建图坐标系）。`init_type: 2` 时 z 轴与重力方向相反，即竖直向上 |
| $I$ | IMU 坐标系，前端位姿 $T_{WI}$ 就是它 |
| $S$ | 子地图坐标系，原点是子地图第一个关键帧的 IMU 位姿 |
| $B$ | 气压计（barometer）所在点 |
| $p_{IB}$ | 气压计在 IMU 系中的位置（杆臂），配置项 `barometer_position_imu` |
| $T_{WS}=(R_{WS},t_{WS})$ | 子地图节点位姿，**优化变量** |
| $p_{SB}$ | 气压计在子地图系中的位置 |
| $e_z=[0,0,1]^T$ | 取 z 分量的单位向量 |
| $b_k$ | 第 $k$ 个观测（对应某个子地图）的偏置，**优化变量** |

变换的写法：$T_{AB}$ 把 $B$ 系下的点变换到 $A$ 系，即 $p_A = T_{AB}\,p_B = R_{AB}p_B + t_{AB}$。

为什么强制 `init_type: 2`？高度因子只取世界系的 z 分量，如果世界系 z 轴不竖直（例如 `init_type: 1` 用单位阵初始化），
"z 分量"就不是"高度"，模型从根上错了。所以 [`ros_interface.cc`](../legkilo/src/interface/ros2/ros_interface.cc) 在启动时直接拒绝这种配置。

---

## 5. 观测模型推导

### 5.1 第一步：气压计在世界系的位置

某一帧激光处理完后，前端给出 IMU 位姿 $T_{WI}$。气压计刚性固定在机体上，所以：

$$
p_{WB} = T_{WI}\,p_{IB} = R_{WI}\,p_{IB} + t_{WI}
$$

注意 $R_{WI}p_{IB}$ 这一项：如果气压计装在 IMU 上方 0.3 m，机体前倾 30°，
它在世界系的高度只增加 $0.3\cos 30^\circ \approx 0.26$ m，而不是 0.3 m。
这就是为什么**气压计不需要配置方向外参，只需要位置外参**：高度是标量，只和安装点的位置有关。

### 5.2 第二步：把它转到子地图坐标系

后端优化的变量不是每一帧的位姿，而是子地图原点 $T_{WS}$。子地图在后端被当作**刚体**：
优化只会整体移动、旋转子地图，不会改变子地图内部各帧之间的相对关系。

因此，先用前端位姿算出气压计在子地图系中的位置：

$$
p_{SB} = T_{WS,\mathrm{frontend}}^{-1}\,T_{WI}\,p_{IB}
$$

这里 $T_{WS,\mathrm{frontend}}$ 是子地图原点的前端位姿（`Submap::getOrigin()`）。
因为子地图是刚体，$p_{SB}$ 一旦算出就是**常量**，在优化过程中不变。

### 5.3 第三步：用优化变量预测高度

优化器给出子地图的当前位姿估计 $(R_{WS}, t_{WS})$ 后，气压计的世界系位置和高度为：

$$
p_{WB} = R_{WS}\,p_{SB} + t_{WS}
$$

$$
\hat h^{true} = e_z^T\left(t_{WS} + R_{WS}\,p_{SB}\right)
$$

这个式子里，$t_{WS}$ 和 $R_{WS}$ 是变量，$p_{SB}$ 是常量。

> 小结：**杆臂 + 帧到子地图变换** 都被折叠进了常量 $p_{SB}$，因此不论代表观测来自子地图的第几帧，
> 因子的形式都一样。

### 5.4 第四步：零点对齐（datum）

模块的"0 m"是它上电或置零时的任意参考，和建图世界系原点无关。
把误差模型中的常数项 $d$ 和第一个偏置 $b_0$ 放在一起看：

$$
h_0 = h^{true}_0 + d + b_0 + n_0
$$

$d$ 和 $b_0$ 只以 $d+b_0$ 的形式出现，**数据无法区分二者**。这是一种冗余自由度，必须人为约定其中一个。
实现中的约定是：

1. 令 $b_0 = 0$，并在 Ceres 里把它设为常量；
2. 用第一个观测节点加入图时的初始位姿（即前端位姿）预测高度，令噪声取 0，解出：

$$
d = h_0 - e_z^T\left(T_{WS_0,\mathrm{init}}\,p_{SB,0}\right)
$$

之后每个观测都先做对齐：

$$
\tilde h_k = h_k - d
$$

这个约定的含义：**第一次观测时，认为前端的高度是对的，气压计只负责约束之后的相对高度变化。**
它不是海拔标定，也不会修正第一个观测节点自身的绝对高度。

### 5.5 最终的高度残差

把第 5.3 节的预测值、偏置和对齐后的测量组合起来，再除以标准差：

$$
r_{h,k} = \frac{e_z^T\left(t_{WS,k} + R_{WS,k}\,p_{SB,k}\right) + b_k - \tilde h_k}{\sigma_{h,k}}
$$

残差为 0 意味着"位姿预测高度 + 当前偏置 = 对齐后的气压读数"。

---

## 6. 偏置随机游走模型推导

### 6.1 为什么偏置不能当常数

第 3.2 节算过，天气造成的几 hPa 变化就是几十米。如果把偏置当常数，长时间运行后气压计会"强行"
把轨迹拉到错误高度。反过来，如果每个观测的偏置完全自由，偏置会吸收掉所有高度信息，气压计就没用了。

需要一个中间模型：**偏置可以变，但变得慢。**

### 6.2 连续时间随机游走（维纳过程）

假设偏置的导数是白噪声：

$$
\dot b(t) = w(t),\qquad E[w(t)w(\tau)] = q_b^2\,\delta(t-\tau)
$$

对 $[t_{k-1}, t_k]$ 积分：

$$
b_k - b_{k-1} = \int_{t_{k-1}}^{t_k} w(\tau)\,\mathrm{d}\tau
$$

它的均值为 0，方差为：

$$
\mathrm{Var}(b_k - b_{k-1}) = \int_{t_{k-1}}^{t_k}\int_{t_{k-1}}^{t_k} q_b^2\,\delta(\tau-s)\,\mathrm{d}\tau\,\mathrm{d}s = q_b^2\,(t_k - t_{k-1})
$$

所以标准差是：

$$
\sigma_{b,k} = q_b\sqrt{\Delta t_k},\qquad \Delta t_k = t_k - t_{k-1}
$$

### 6.3 得到偏置残差

$$
r_{b,k} = \frac{b_k - b_{k-1}}{q_b\sqrt{\Delta t_k}}
$$

三个要点：

- **单位**：$\sigma_b$ 是米，$\sqrt{\Delta t}$ 是 $\sqrt{s}$，所以 $q_b$（`barometer_bias_random_walk`）的单位是 $\mathrm{m}/\sqrt{\mathrm{s}}$；
- **自动适应缺测**：如果中间有子地图没拿到气压数据，$\Delta t$ 会变大，约束自动放宽，这符合"时间越久、偏置可能变得越多"的直觉；
- **$\Delta t$ 用传感器采样时间**，而不是子地图编号差。

例：$q_b = 0.02\,\mathrm{m}/\sqrt{\mathrm{s}}$，相邻子地图相隔 10 s，则 $\sigma_b = 0.02\sqrt{10} \approx 0.063$ m；
相隔 100 s 则约 0.2 m。

### 6.4 $q_b$ 的物理直觉

- $q_b$ **越大**：偏置可自由变化，容许更大的气压漂移，但对激光高度漂移的纠正越弱；
- $q_b$ **越小**：气压计更像一把"绝对尺子"，纠正力强，但遇到天气变化时可能把轨迹拉错。

---

## 7. 时间关联与噪声膨胀推导

### 7.1 时间戳从哪里来

驱动协议没有硬件采样时间。驱动把"主机收到这条串口记录的时刻"作为时间戳，
再加上配置的固定偏移：

$$
t_{\mathrm{sample}} = t_{\mathrm{receive}} + \Delta t_{\mathrm{offset}}
$$

`barometer_time_offset` 为正时，观测时间往后移动。

### 7.2 因果关联：只用"过去"的样本

激光帧时间 $t_{\mathrm{frame}}$ 取扫描结束时刻。从缓存里选：

$$
t_{\mathrm{sample}}^{\star} = \max_{t_{\mathrm{sample}} \le t_{\mathrm{frame}}} t_{\mathrm{sample}},\qquad
t_{\mathrm{frame}} - t_{\mathrm{sample}}^{\star} \le \tau_{\max}
$$

$\tau_{\max}$ 是 `barometer_max_age`。这样做的好处：

- 不用等未来数据，不增加延迟；
- 不做插值或外推，避免引入模型假设；
- 数据缺失或过期时直接跳过，SLAM 照常运行。

### 7.3 时间差带来的额外误差

样本比帧早 $\Delta\tau = t_{\mathrm{frame}} - t_{\mathrm{sample}}$，这段时间里机体可能已经上下移动了。
如果竖直速度不超过 $v_{z,\max}$，则高度差的上界为：

$$
|\Delta h| \le v_{z,\max}\,\Delta\tau
$$

把它近似为一个与传感器噪声独立、标准差为 $v_{z,\max}\Delta\tau$ 的误差。独立误差的方差相加：

$$
\sigma_{h,k}^2 = \sigma_h^2 + \left(v_{z,\max}\,\Delta\tau_k\right)^2
$$

$$
\sigma_{h,k} = \sqrt{\sigma_h^2 + \left(v_{z,\max}\,\Delta\tau_k\right)^2}
$$

代码里用 `std::hypot(a, b)` 计算 $\sqrt{a^2+b^2}$，数值更稳定。

例：$\sigma_h = 0.5$ m，$v_{z,\max} = 2$ m/s，$\Delta\tau = 0.1$ s，则 $\sigma = \sqrt{0.25+0.04} \approx 0.54$ m。

> 注意：`barometer_max_vertical_speed` 只用于这个噪声估计，不是速度测量，也不限制实际运动。

---

## 8. 从概率到代价函数：为什么除以 $\sigma$

假设测量噪声是高斯分布 $n \sim \mathcal N(0, \sigma^2)$，那么给定变量 $x$ 时观测的似然为：

$$
p(z\mid x) \propto \exp\left(-\frac{(f(x)-z)^2}{2\sigma^2}\right)
$$

所有因子相互独立时，最大后验估计（MAP）就是最大化似然的乘积，取负对数后变成求和：

$$
x^{\star} = \arg\max_x \prod_i p(z_i\mid x) = \arg\min_x \sum_i \frac{(f_i(x)-z_i)^2}{\sigma_i^2} = \arg\min_x \sum_i r_i^2
$$

其中 $r_i = \frac{f_i(x)-z_i}{\sigma_i}$。**除以 $\sigma$ 叫"白化"**：它把不同单位、不同精度的残差统一成无量纲的"多少个标准差"，
这样激光里程计边（米、弧度）、高度因子（米）和偏置因子（米）就能放进同一个代价函数里比较。

一个直观结论：**$\sigma$ 越小，这条约束的权重 $1/\sigma^2$ 越大。** 调参本质上就是调各类约束的 $\sigma$。

本次的总代价为：

$$
J = \sum_{j} r_{odom,j}^T r_{odom,j} + \sum_k \rho\left(r_{h,k}^2\right) + \sum_k r_{b,k}^2
$$

---

## 9. 鲁棒核与粗差门限

气压计会遇到开关门、阵风等突发扰动，产生远超 $\sigma$ 的"粗差"。纯二次代价对粗差非常敏感
（误差 10 倍，代价 100 倍）。实现中有两层保护。

### 9.1 第一层：加因子前的硬门限

用当前位姿估计计算"创新"（innovation，即加入前的预测误差）：

$$
\nu_k = e_z^T\left(T_{WS,k}\,p_{SB,k}\right) + b_{k-1} - \tilde h_k
$$

若 $|\nu_k| >$ `barometer_max_residual`，直接拒绝，不加因子。新偏置的初值取上一个偏置 $b_{k-1}$。
门限用未归一化的米为单位，代码里先算创新、后算 $\sigma$。

> 门限不宜过小：如果激光高度本身已经漂了几米，过小的门限会把正确的气压观测也拒掉，反而失去纠正机会。

### 9.2 第二层：Huber 鲁棒核

通过门限的观测仍可能偏大。Huber 核把大残差的代价从二次改为线性。设 $s = r^2$，$\delta$ 为 `barometer_loss_scale`，分两段定义：

当 $s \le \delta^2$ 时：

$$
\rho(s) = s
$$

当 $s > \delta^2$ 时：

$$
\rho(s) = 2\delta\sqrt{s} - \delta^2
$$

在 $|r| \le \delta$ 时与最小二乘相同；超过后梯度大小恒定，单个异常值无法无限"拉扯"位姿。
由于 $r$ 已经除以 $\sigma$，$\delta = 2$ 的意思是"超过 2 个标准差后开始降权"。

---

## 10. 雅可比推导（理解 AutoDiff 在算什么）

实现使用 Ceres 的 `AutoDiffCostFunction`，雅可比由自动微分计算，不需要手写。
但推导一遍能帮助你理解每个变量如何影响残差，也能理解测试里为什么检查这些数值。

### 10.1 对平移和偏置

$$
\frac{\partial r_h}{\partial t_{WS}} = \frac{1}{\sigma}\,e_z^T = \frac{1}{\sigma}[0,\,0,\,1],\qquad
\frac{\partial r_h}{\partial b} = \frac{1}{\sigma}
$$

含义：只有平移的 z 分量影响高度，x、y 方向的梯度为 0。**高度因子不会约束水平位置。**

### 10.2 对旋转

用右扰动 $R \leftarrow R\exp(\delta\theta^\wedge) \approx R(I + \delta\theta^\wedge)$：

$$
R(I+\delta\theta^\wedge)\,p_{SB} = R\,p_{SB} + R\,(\delta\theta \times p_{SB}) = R\,p_{SB} - R\,[p_{SB}]_\times\,\delta\theta
$$

所以：

$$
\frac{\partial r_h}{\partial \delta\theta} = -\frac{1}{\sigma}\,e_z^T R_{WS}\,[p_{SB}]_\times
$$

含义：

- 若 $p_{SB} = 0$（气压计恰好在子地图原点），旋转对残差没有影响；
- 杆臂越长，俯仰、横滚对高度的影响越大，高度因子对姿态也会产生微弱约束；
- 绕竖直轴的偏航不改变高度（可以验证 $e_z^T R[p]_\times$ 在偏航方向的分量为 0）。

Ceres 实际对四元数的 4 个分量求导，再通过 `EigenQuaternionManifold` 投影到 3 维切空间，结果与上式等价。

### 10.3 偏置因子

$$
\frac{\partial r_b}{\partial b_k} = \frac{1}{\sigma_b},\qquad \frac{\partial r_b}{\partial b_{k-1}} = -\frac{1}{\sigma_b}
$$

---

## 11. 实现总流程

```mermaid
flowchart TD
    A[串口模块输出 ASCII 记录] --> B[height_sensor_driver 解析]
    B --> C["发布 /height_sensor/height_stamped<br/>PointStamped, point.z = 高度"]
    C --> D["RosInterface::barometerCallback<br/>检查 frame_id, 加时间偏移"]
    D --> E[("HeightBuffer<br/>单调递增的高度缓存")]
    F[激光帧完成前端处理] --> G["RosInterface::run()<br/>latestBefore(end_time, max_age)"]
    E --> G
    G --> H["Backend::addFrame(..., optional height)"]
    H --> I[("frame_queue_")]
    I --> J["Backend::workerLoop<br/>本子地图尚无观测时，计算 p_SB 并记下"]
    J --> K{子地图结束?}
    K -- 否 --> I
    K -- 是 --> L["finalizeCurrentSubmap<br/>addNode → addBarometerHeight"]
    L --> M["FactorGraph::addBarometerHeight<br/>检查 → datum → 门限 → σ → 加因子"]
    M --> N["optimize(): ceres::Solve<br/>写 barometer_factors.csv"]
    N --> O[优化位姿回写子地图]
```

用文字概括为 5 步：

1. **采集**：驱动解析串口，按主机接收时刻打时间戳，发布高度；
2. **缓存**：SLAM 节点订阅后存入只接受单调时间的缓存；
3. **关联**：每帧激光处理完，取不晚于帧时刻的最新样本，随帧送入后端队列；
4. **选代表**：后端每个子地图只保留第一个可用的高度观测，并把杆臂和帧位置折算成 $p_{SB}$；
5. **建图优化**：子地图完成时加节点、加高度因子和偏置因子，求解。

---

## 12. 代码逐层精读

### 12.1 驱动层：[`height_sensor_driver/`](../height_sensor_driver/)

| 文件 | 职责 |
| --- | --- |
| [`protocol.py`](../height_sensor_driver/height_sensor_driver/protocol.py) | 纯协议：配置指令常量、`AsciiParser` 拆包，不依赖 ROS 和硬件 |
| [`serial_port.py`](../height_sensor_driver/height_sensor_driver/serial_port.py) | 用标准库 `termios` 打开串口，8N1 原始模式，`TIOCEXCL` 独占 |
| [`node.py`](../height_sensor_driver/height_sensor_driver/node.py) | ROS 2 节点：连接、配置、轮询、重连、定时发布 |

**拆包的难点**是串口一次读到的字节可能是半条记录，也可能是好几条。`AsciiParser.feed()` 的策略：

1. 新数据追加到缓冲区；
2. 以"换行符"或"下一条记录的 `Pressure=`"作为一条记录的结束；
3. 找不到结束符就等下一次读取，**绝不提前解析末尾的数字**（`Height=1` 可能是 `Height=12.3` 的前半段）；
4. 缓冲区超过上限时丢弃旧内容，防止噪声让内存无限增长。

**时间戳的处理**在 `node.py` 的 `_tick()` 中：每解析出一个有效样本，立即用 `get_clock().now()` 记下接收时刻，
存为 `pending_sample`。`_publish_pending()` 由独立定时器触发，发布时**复用这个时间戳**，不用发布时刻，
因此定时器的延迟不会污染时间。`PointStamped` 的 header 与同条记录的 `FluidPressure` 完全一致。

为什么用 `PointStamped` 而不是 `Float64`？因为 `std_msgs/Float64` 没有 header，无法做时间同步。
`PointStamped` 只用 `point.z`，x、y 无意义，它不是可做 TF 变换的三维点。

### 12.2 时间缓存：[`common/barometer.hpp`](../legkilo/src/common/barometer.hpp)

```cpp
struct HeightSample {
    double timestamp = 0.0;  // 修正后的接收时间 [s]
    double height = 0.0;     // 模块高度 [m]，向上为正
};
```

`HeightBuffer` 只有两个接口：

- `push(sample)`：拒绝 NaN/Inf、负时间、**不严格递增**的时间戳。重复和乱序样本都会被丢掉。最多存 4096 个样本。
- `latestBefore(frame_time, max_age)`：
  1. 从队首开始，只要第二个样本也不晚于 `frame_time`，就弹出第一个（它已经不是"最新的过去样本"了）；
  2. 此时队首就是不晚于 `frame_time` 的最新样本；
  3. 如果它在未来，或比帧早超过 `max_age`，返回 `std::nullopt`。

弹出旧样本的副作用是缓存不会无限增长。代价是这个函数要求 `frame_time` 单调递增，
时间回退（例如 bag 循环播放）时需要重启建图。

> `HeightBuffer` 自身不加锁，由调用者保证同步（见第 14 节）。

### 12.3 ROS 接口：[`interface/ros2/ros_interface.cc`](../legkilo/src/interface/ros2/ros_interface.cc)

**初始化**（`initParamAndReset`）：读取 `barometer_*` 参数并检查：

- 必须是 LIO/KILO 模式且 `init_type: 2`；
- topic、frame 非空，时间偏移有限，`max_age` 为正。

配置不合法时抛出 `std::invalid_argument`，启动即失败，避免带着错误配置静默运行。

**订阅**（`subscribeLidar`）：订阅挂在 `lidar_node_` 上，用 `rclcpp::SensorDataQoS()`
（best effort，与驱动的 `qos_profile_sensor_data` 匹配）。

**回调**（`barometerCallback`）：

```cpp
if (msg->header.frame_id != barometer_frame_) { /* 警告并丢弃 */ return; }
const HeightSample sample{ros_compat::toSec(msg->header.stamp) + barometer_time_offset_, msg->point.z};
std::lock_guard<std::mutex> lock(mutex_);
if (!height_buffer_.push(sample)) { /* 警告：非法/重复/乱序 */ }
```

**主循环**（`run()`）：前端处理完一帧且结果有效后：

```cpp
std::optional<HeightSample> height;
if (barometer_enabled_) {
    std::lock_guard<std::mutex> lock(mutex_);
    height = height_buffer_.latestBefore(end_time, barometer_max_age_);
}
backend_->addFrame(cloud_body, T_WI, end_time, match_types, height);
```

注意 `height` 是 `std::optional`：没有数据时传 `nullopt`，后端会跳过高度约束，其余流程不变。
这让"关闭融合"和"传感器掉线"都走同一条安全路径。

### 12.4 后端：[`core/slam/backend/backend.cc`](../legkilo/src/core/slam/backend/backend.cc)

**数据结构**（`backend.h`）：

```cpp
struct Frame {                       // 队列元素，新增 height 字段
    ...
    std::optional<HeightSample> height;
};
struct SubmapHeight {                // 当前子地图选中的代表观测
    HeightSample sample;
    double frame_timestamp;
    Eigen::Vector3d sensor_in_submap; // 即 p_SB
};
std::optional<SubmapHeight> current_submap_height_;
```

**构造函数**读取并检查 `barometer_position_imu`（必须是 3 个有限值），存为 `barometer_position_imu_`，即 $p_{IB}$。

**`workerLoop` 中的选择逻辑**：

```cpp
if (is_keyframe) current_submap_->addFrame(current_cloud, current_pose);
if (barometer_enabled_ && frame.height && !current_submap_height_ && current_submap_->getNumFrames() > 0) {
    const Eigen::Isometry3d frame_in_submap = current_submap_->getOrigin().inverse() * current_pose;
    current_submap_height_ = SubmapHeight{*frame.height, frame.timestamp,
                                          frame_in_submap * barometer_position_imu_};
}
if (!is_keyframe) continue;
```

逐条解释四个条件：

| 条件 | 作用 |
| --- | --- |
| `barometer_enabled_` | 融合开关 |
| `frame.height` | 这一帧确实关联到了高度 |
| `!current_submap_height_` | 本子地图还没有代表观测，保证"每个子地图最多一个" |
| `getNumFrames() > 0` | 子地图已有原点，`getOrigin()` 才有意义 |

关键的一行 `frame_in_submap * barometer_position_imu_` 就是第 5.2 节的公式：

$$
p_{SB} = T_{WS,\mathrm{frontend}}^{-1}\,T_{WI}\,p_{IB}
$$

其中 $T_{WS,\mathrm{frontend}}^{-1}\,T_{WI}$ 对应代码变量 `frame_in_submap`，$p_{IB}$ 对应 `barometer_position_imu_`。

为什么把原来的 `if (!is_keyframe) continue;` 往后挪？因为**非关键帧也可以提供高度观测**。
子地图首帧刚好没有气压数据时，后面的非关键帧也能补上。

**为什么每个子地图只要一个观测？**

- 子地图在后端是刚体，只有一个位姿变量，多个观测约束的是同一个自由度；
- 10 Hz 气压数据相邻样本高度相关，误差并不独立。若每帧都加因子，相当于把同一信息重复计数几十次，
  优化器会对气压计过度自信。

**`finalizeCurrentSubmap`** 中，先加节点再加高度：

```cpp
factor_graph_->addNode(current_submap_->getId(), current_submap_->getOriginOpti());
if (current_submap_height_) {
    factor_graph_->addBarometerHeight(id, height.sensor_in_submap, height.sample, height.frame_timestamp);
}
factor_graph_->optimize();
...
current_submap_height_.reset();   // 两个退出路径都要清空，避免带到下一个子地图
```

### 12.5 因子定义：[`factor_graph/barometer_factor.h`](../legkilo/src/core/slam/backend/factor_graph/barometer_factor.h)

```cpp
struct BarometerHeightFactor {
    Eigen::Vector3d sensor_in_submap;   // p_SB
    double height;                      // 对齐后的高度
    double sigma;
    template <typename T>
    bool operator()(const T* const t, const T* const q, const T* const bias, T* residual) const {
        const Eigen::Map<const Eigen::Quaternion<T>> rotation(q);          // q 内存序 xyzw
        const Eigen::Matrix<T, 3, 1> rotated = rotation * sensor_in_submap.cast<T>();
        residual[0] = (t[2] + rotated.z() + bias[0] - T(height)) / T(sigma);
        return true;
    }
};
```

与第 5.5 节公式一一对应：`t[2]` 是 $e_z^T t_{WS}$，`rotated.z()` 是 $e_z^T R_{WS}p_{SB}$，`bias[0]` 是 $b_k$。

几个 Ceres 细节：

- **模板参数 `T`**：自动微分时 `T` 是 `ceres::Jet`，带着导数一起计算，所以所有常量都要 `cast<T>()` 或写成 `T(x)`；
- **四元数内存序**：`Eigen::Map<Quaternion>` 按 xyzw 读取，与 `PoseParam::q` 和 `EigenQuaternionManifold` 一致；
- **`AutoDiffCostFunction<Factor, 1, 3, 4, 1>`**：残差 1 维，参数块依次为 3（平移）、4（四元数）、1（偏置）。

`BarometerBiasFactor` 更简单，就是第 6.3 节的 $r_b$，参数块尺寸为 `<1, 1, 1>`。

### 12.6 因子图接入：[`factor_graph/factor_graph.cc`](../legkilo/src/core/slam/backend/factor_graph/factor_graph.cc)

**构造函数**读取并检查参数：所有噪声、门限、核参数都必须有限且为正，否则抛异常。
（$\sigma=0$ 会导致除零、权重无穷大。）

**`addBarometerHeight`** 按顺序做 7 件事：

```text
① 防御检查  → ② 取上一偏置 / 确定 datum → ③ 对齐测量 → ④ 计算创新并门限
→ ⑤ 计算 σ → ⑥ 注册偏置参数块并挂偏置因子 → ⑦ 挂高度因子（Huber）
```

**① 防御检查**，任何一项不满足都返回 `false`：

- 融合未开启；节点不存在；该节点已有观测；
- $p_{SB}$、高度、时间戳不是有限值；
- 样本在帧之后（未来数据），或比帧早超过 `max_age`。

**② 上一偏置或 datum**：

```cpp
if (last_barometer_node_) {
    elapsed = sample.timestamp - previous.sample.timestamp;
    if (elapsed <= 0.0) return false;          // 同一物理样本不计两次
    bias = barometer_biases_.at(*last_barometer_node_);   // 新偏置初值 = 上一偏置的当前估计
} else {
    barometer_datum_ = sample.height - (initial_poses_.at(id) * sensor_in_submap).z();   // 第 5.4 节
}
```

`elapsed <= 0` 这一检查很重要：如果两个子地图很短，它们可能关联到**同一个**气压样本。
第二次再加就是重复计数，必须拒绝。

**③④ 对齐与门限**（第 5.4、9.1 节）：

```cpp
const double aligned_height = sample.height - barometer_datum_;
const double predicted = (poses_.at(id).toIsometry() * sensor_in_submap).z() + bias;
if (std::abs(predicted - aligned_height) > barometer_max_residual_) { /* 拒绝 */ return false; }
```

**⑤ 噪声膨胀**（第 7.3 节）：

```cpp
const double age = frame_timestamp - sample.timestamp;
const double sigma = std::hypot(barometer_height_sigma_, barometer_max_vertical_speed_ * age);
```

**⑥ 偏置参数块**：

```cpp
auto& current_bias = barometer_biases_.emplace(id, bias).first->second;
problem_->AddParameterBlock(&current_bias, 1);
if (!last_barometer_node_) {
    problem_->SetParameterBlockConstant(&current_bias);      // b_0 = 0 固定
} else {
    // σ_b = q_b * sqrt(Δt)，第 6.3 节
    problem_->AddResidualBlock(walk, nullptr, &barometer_biases_.at(*last_barometer_node_), &current_bias);
}
```

这里有一个**内存陷阱**：Ceres 只记住参数块的**指针**，优化时直接读写这块内存。
所以偏置存在 `std::map<NodeType, double>` 中。`std::map` 插入新元素不会移动已有元素；
若用 `std::vector<double>`，扩容会搬家，Ceres 手里的旧指针就成了悬空指针。
同样的原因，析构函数里先 `problem_.reset()` 释放 Ceres，再让 map 析构。

**⑦ 高度因子**：

```cpp
problem_->AddResidualBlock(height, new ceres::HuberLoss(barometer_loss_scale_), pose.t, pose.q, &current_bias);
```

`pose.t`、`pose.q` 是已经由 `addNode` 注册过的同一块内存，所以高度因子和里程计边共享这个节点变量，
优化时会互相"拉扯"，最终达到加权平衡。

**`optimize()`** 求解后写出 `barometer_factors.csv`，原因是现有的 g2o 文件只能表达 SE3 顶点和相对位姿边，
无法表达标量高度和偏置因子。

---

## 13. 一个可以手算的完整例子

这个例子来自 [`test/test_barometer.cc`](../legkilo/test/test_barometer.cc) 的 `testGraph`，建议对照代码一起看。

**设定**：

- 三个子地图，真实高度分别为 0、1、2 m；
- 激光往上漂，前端给出的高度是 0、2、4 m；
- 气压计装在子地图原点上方 0.3 m：$p_{SB} = [0, 0, 0.3]^T$；
- 模块读数（零点任意）：100.3、101.3、102.3 m，采样时间 10、11、12 s；
- 参数：$\sigma_h = 0.05$ m，$q_b = 0.001\,\mathrm{m}/\sqrt{\mathrm{s}}$，里程计平移 $\sigma = 1.0$ m。

**第 1 步，节点 0（第一次观测）**：

$$
d = 100.3 - (0 + 0.3) = 100.0,\qquad \tilde h_0 = 0.3,\qquad b_0 = 0
$$

其中 $b_0$ 被固定为常量。

**第 2 步，节点 1**：对齐后的测量为

$$
\tilde h_1 = 101.3 - 100 = 1.3
$$

预测高度为 $2 + 0.3 + 0 = 2.3$，于是创新为

$$
\nu_1 = 2.3 - 1.3 = 1.0\,\mathrm{m}
$$

它小于门限 5 m，通过检查。

$$
\sigma_{b,1} = 0.001\sqrt{1} = 0.001\,\mathrm{m}
$$

**第 3 步，节点 2**：$\tilde h_2 = 2.3$，预测 4.3，$\nu_2 = 2.0$ m，通过。

**第 4 步，比较权重**：如果把节点 2 拉到 2 m，

- 高度残差从 $2.0/0.05 = 40$ 降到 0，代价减少 $40^2 = 1600$；
- 里程计边残差约 $1.0/1.0 = 1$，代价只增加 1 左右；
- 偏置因子的 $\sigma_b$ 极小，偏置几乎不能变，无法"吸收"高度差。

所以优化后节点 2 的高度约为 2 m，测试要求误差小于 0.05 m。节点 0 是图的第一个节点，被固定，不会移动。

**同一个测试还验证了这些拒绝分支**：

| 调用 | 结果 | 原因 |
| --- | --- | --- |
| 节点 1，采样时间 10.0（与节点 0 相同） | 拒绝 | 同一物理样本 |
| 节点 1，采样 11.0，帧 10.9 | 拒绝 | 未来数据 |
| 节点 1，采样 11.0，帧 11.3 | 拒绝 | 超过 `max_age` = 0.2 s |
| 节点 1，读数 999 | 拒绝 | 创新远超门限 |
| 节点 1 再加一次 | 拒绝 | 每个子地图最多一个观测 |

**动手练习**：把 $q_b$ 改成 1.0 再想一想，偏置可以自由变化后，节点 2 还能被拉回 2 m 吗？（答案见第 18 节。）

---

## 14. 线程与数据安全

| 线程 | 做什么 | 访问的高度数据 |
| --- | --- | --- |
| lidar executor 线程 | 激光回调、**气压回调** | 写 `height_buffer_`（持 `mutex_`） |
| 主处理线程 `run()` | 前端处理、查询高度 | 读 `height_buffer_`（持 `mutex_`） |
| 后端 worker 线程 | 子地图管理、因子图、Ceres | 只读队列里拷贝过来的 `Frame::height` |

设计要点：

- `HeightBuffer` 只在 ROS 接口层被访问，用已有的 `mutex_` 保护；
- 高度随 `Frame` **按值**进入后端队列（`addFrame` 内部本就持 `mutex_queue_`），后端线程不碰 ROS 层的缓存；
- `FactorGraph` 只被后端 worker 线程调用，无需额外加锁。

这是"数据随消息走"的模式：比让后端去 ROS 层查询共享状态更简单，也不会产生新的锁顺序问题。

---

## 15. 配置、运行与调参

### 15.1 配置文件 [`config/mid360_barometer.yaml`](../legkilo/config/mid360_barometer.yaml)

| 参数 | 示例值 | 含义 | 调大的效果 |
| --- | --- | --- | --- |
| `barometer_enable` | true | 总开关，缺省为 false | - |
| `barometer_topic` | `/height_sensor/height_stamped` | 带时间戳的高度话题 | - |
| `barometer_frame_id` | `height_sensor_link` | 必须与驱动一致 | - |
| `barometer_time_offset` | 0.0 s | 时间修正 | 观测时间后移 |
| `barometer_max_age` | 0.2 s | 关联允许的最大时间差 | 更容易关联，但时间误差更大 |
| `barometer_position_imu` | [0,0,0] m | 杆臂 $p_{IB}$，**需要实测** | - |
| `barometer_height_sigma` | 0.5 m | $\sigma_h$ | 更不信气压计 |
| `barometer_bias_random_walk` | 0.02 m/√s | $q_b$ | 更容许气压漂移，纠正力更弱 |
| `barometer_loss_scale` | 2.0 | Huber 的 $\delta$ | 更晚开始降权 |
| `barometer_max_residual` | 10 m | 加因子前的门限 | 更少拒绝，但更易混入粗差 |
| `barometer_max_vertical_speed` | 2 m/s | 噪声膨胀用的 $v_{z,\max}$ | 时间差的惩罚更大 |

当前数值只是能跑通的初值，**没有经过实物标定**。

### 15.2 运行

```bash
source /opt/ros/humble/setup.bash
cd /home/x/workspace/austin_code/kilo_map_ws
colcon build --packages-select height_sensor_driver legkilo --cmake-args -DLEGKILO_BUILD_TESTS=ON
source install/setup.bash

# 实机：同时启动高度计驱动和 SLAM（雷达驱动需另外启动）
ros2 launch legkilo mid360_barometer.launch.py

# 回放 bag：不启动驱动，使用仿真时间
ros2 launch legkilo mid360_barometer.launch.py start_height_sensor:=false use_sim_time:=true
ros2 bag play /绝对路径/记录 --clock
```

启动前需要修改两处：

1. [`height_sensor.yaml`](../height_sensor_driver/config/height_sensor.yaml) 中的串口路径；
2. `mid360_barometer.yaml` 中实测的 `barometer_position_imu`。

运行规则：开机初始化阶段保持静止；运行期间不要硬件置零，也不要改软件高度偏移，否则 datum 失效，需要重启建图。

### 15.3 推荐的调参顺序

1. **先确定符号和单位**：手持传感器上下移动 1 m，确认 `point.z` 增加约 1 m；
2. **测白噪声 $\sigma_h$**：静止采集几分钟，计算高度的短时标准差（去掉缓慢趋势后）；
3. **估计 $q_b$**：静止采集较长时间（例如 30 分钟），看高度漂移 $\Delta h$ 随时间 $T$ 的变化，粗略取 $q_b \approx \Delta h/\sqrt{T}$；
4. **测时间延迟**：快速上下运动，对比气压高度与 LIO 高度曲线的时间偏移，填入 `barometer_time_offset`；
5. **已知高差验证**：在已知层高的楼梯上往返，检查后端轨迹的楼层高差。

---

## 16. 结果检查与常见问题

### 16.1 看哪里

- **日志**：`Added barometer factor: submap=... height=... sigma=...` 表示观测进入了优化；
  `No synchronized barometer height` 表示这一帧没关联到高度；`Reject barometer height` 表示被门限拒绝。
- **CSV**：每次优化覆盖写出 `legkilo/result/<temp_result_save_folder>/barometer_factors.csv`。

| 列 | 含义 |
| --- | --- |
| `node_id` | 子地图 ID |
| `sample_time` | 气压采样时间 |
| `raw_height` | 模块原始高度 $h_k$ |
| `aligned_height` | 对齐后高度 $\tilde h_k$ |
| `sensor_height` | 优化后的预测高度 $e_z^T(T_{WS}p_{SB})$ |
| `bias` | 优化后偏置 $b_k$ |
| `residual` | 未归一化残差（米）= `sensor_height + bias - aligned_height` |
| `sigma` | 本观测的 $\sigma_{h,k}$ |

建议画两张图：`bias` 随时间的曲线应该平滑缓变；`residual/sigma` 大多应在 ±2 之内。

- **轨迹**：查看后端子地图和导出的 BACKEND 轨迹。实时的 `/Odometry`、`/path`、`/cloud_registered` 来自前端，**看不到后端的高度修正**。

### 16.2 常见问题

| 现象 | 可能原因 |
| --- | --- |
| 从来没有 `Added barometer factor` | `frame_id` 不一致；时间基不同（实时高度配旧 bag）；`max_age` 太小 |
| 启动直接报错 | `init_type` 不是 2，或 LO 模式，或参数非正 |
| 大量 `Reject` | `max_residual` 太小，或激光高度漂移已经很大；也可能是高度符号反了 |
| 偏置剧烈跳动 | $q_b$ 太大，或气流扰动严重 |
| 加了气压后轨迹反而变差 | $\sigma_h$ 太小（过度信任）；杆臂填错；时间偏移错误 |
| 子地图内部仍然倾斜 | 设计如此：子地图作为刚体修正，内部形变修不了；可减小子地图规模 |

---

## 17. 设计取舍与局限

### 17.1 为什么放在后端而不是前端 IESKF

| 方面 | 前端 IESKF 融合 | 本次后端融合 |
| --- | --- | --- |
| 受益输出 | 实时位姿、局部地图 | 子地图、全局地图、后端轨迹 |
| 改动量 | 扩展状态与协方差，处理迭代更新和去畸变时序 | 只加两种因子，复用已有优化流程 |
| 优点 | 实时纠正竖直退化 | 能和回环一起调整历史位姿；残差、偏置易检查 |
| 缺点 | 气压异常直接污染前端 | 修不了子地图内部形变，不改善实时里程计 |

后端方案改动小、风险低，适合作为第一步。若实时竖直稳定性是首要目标（楼梯、长走廊），
下一步应把气压偏置加进 IESKF 状态。注意，同一观测若前后端都用，就是重复计数，需要处理相关性。

### 17.2 可观性限制

只有激光/IMU 和气压计时，下面三件事在缓慢变化时**本质上无法区分**：

- 真实高度在缓慢变化；
- 激光高度在缓慢漂移；
- 气压偏置在缓慢漂移。

随机游走模型只是用 $q_b$ 指定"偏置大概变多快"的先验，不能消除这种歧义。
回环（回到同一位置说明高度相同）或其它绝对高度参考才能真正区分它们。

### 17.3 其它已知局限

- 代表观测被门限拒绝后，该子地图不会改用其他观测；
- 每个子地图只用一个观测，并不保证不同子地图的气压噪声完全独立；
- 第一个观测节点的绝对高度由前端决定（datum 约定），气压计只约束其后的相对变化；
- 只接入了 ROS 2，ROS 1 接口行为不变；
- `factor_graph.g2o` 无法完整重放新增因子，CSV 只是诊断快照；
- 提交里误带了编译产物 `legkilo/launch_ros2/mid360_barometer.launch.cpython-310.pyc`，应从版本库移除。

---

## 18. 练习题

1. **推导**：若相邻观测间隔 25 s，$q_b = 0.02\,\mathrm{m}/\sqrt{\mathrm{s}}$，偏置因子的 $\sigma_b$ 是多少？
2. **推导**：杆臂 $p_{SB} = [0, 0, 0.5]^T$，子地图绕 y 轴转 $\theta$，高度预测比 $\theta=0$ 时少多少？
3. **代码**：如果把 `workerLoop` 中的 `!current_submap_height_` 条件去掉会怎样？`addBarometerHeight` 里哪一项检查会拦住重复？
4. **代码**：如果把 `barometer_biases_` 从 `std::map` 换成 `std::vector`，会出现什么 bug？
5. **思考**：第 13 节例子中把 $q_b$ 改成 1.0，节点 2 还能被拉回 2 m 吗？
6. **实验**：在 `test_barometer.cc` 中给 `lever` 加 x 分量，并给节点加俯仰角，验证高度因子是否仍然正确。

**参考答案**：

1. $\sigma_b = 0.02\times\sqrt{25} = 0.1$ m。
2. 高度为 $0.5\cos\theta$，少了 $0.5(1-\cos\theta)$；$\theta = 30^\circ$ 时约 0.067 m。
3. 每帧都会覆盖代表观测，最终用子地图最后一个有高度的帧；`addBarometerHeight` 里的 `barometer_observations_.count(id)` 检查仍保证每个节点只有一个因子，但选的帧变了。
4. `vector` 扩容会移动元素，Ceres 保存的旧指针悬空，优化时读写非法内存，表现为结果错乱或崩溃。
5. 基本不能。偏置因子的 $\sigma_b = 1$ m，"偏置变 2 m"的代价约为 $2^2 = 4$，与里程计边的代价相当，
   高度误差会被偏置和位姿分摊，节点 2 只会被部分拉回。这正是第 6.4 节说的纠正力和抗漂移之间的权衡。
6. 参考 `testLeverArmAndJacobian`：先构造满足模型的测量值，检查残差为 0，再用数值差分对比雅可比。

---

## 附录：推荐源码阅读顺序

1. [`common/barometer.hpp`](../legkilo/src/common/barometer.hpp)：数据结构和时间同步，最短最独立；
2. [`factor_graph/barometer_factor.h`](../legkilo/src/core/slam/backend/factor_graph/barometer_factor.h)：两个残差，对照第 5、6 节；
3. [`factor_graph/factor_graph.cc`](../legkilo/src/core/slam/backend/factor_graph/factor_graph.cc) 的 `addBarometerHeight` 和 `optimize`；
4. [`backend/backend.cc`](../legkilo/src/core/slam/backend/backend.cc) 的 `workerLoop` 和 `finalizeCurrentSubmap`；
5. [`interface/ros2/ros_interface.cc`](../legkilo/src/interface/ros2/ros_interface.cc) 的 `barometerCallback` 和 `run`；
6. [`height_sensor_driver/`](../height_sensor_driver/)：驱动；
7. [`test/test_barometer.cc`](../legkilo/test/test_barometer.cc)：用测试检验理解。
