# GenZ-ICP 算法学习指南：自适应加权的点到面 + 点到点 ICP

> 本文讲解 GenZ-ICP（*Generalizable and Degeneracy-Robust LiDAR Odometry Using an Adaptive Weighting*，
> IEEE RA-L 2024，[论文](https://arxiv.org/abs/2411.06766)）的原理与源码实现，面向刚接触激光里程计的读者。
>
> 源码位于相邻工作空间 `colcon_ws/src/genz-icp/`，文中路径相对于该目录，例如 `cpp/genz_icp/core/Registration.cpp`。
> GenZ-ICP 基于 KISS-ICP 修改而来，体素地图、自适应阈值、运动预测等模块与 KISS-ICP 基本相同，
> 核心创新集中在 `Registration.cpp` 和 `VoxelHashMap.cpp` 的对应点分类与加权上。

---

## 目录

1. 一句话理解 GenZ-ICP
2. 预备知识：ICP、点到点与点到面
3. 核心问题：点到面在走廊里为什么会失效
4. 整体流程
5. 预处理与自适应体素降采样
6. 运动预测与去畸变
7. 局部地图：体素哈希表
8. 对应点搜索与平面判定
9. 两种残差与雅可比推导
10. 自适应权重 $\alpha$：GenZ-ICP 的核心
11. 鲁棒核：Geman-McClure
12. 高斯-牛顿求解与位姿更新
13. 自适应阈值
14. 地图更新
15. 参数与调参
16. 与 KISS-ICP、kilo-map 前端的对比
17. 实现细节与局限
18. 练习题

---

## 1. 一句话理解 GenZ-ICP

GenZ-ICP 是一个**纯激光**里程计：每来一帧点云，就把它和局部地图配准，得到当前位姿。
它的特点在于配准时**同时使用两种误差**：

- **点到面**（point-to-plane）：精度高，但在走廊、隧道等场景会"打滑"；
- **点到点**（point-to-point）：精度稍差，但各个方向都能约束。

每次迭代根据"当前有多少点落在平面上"自动计算一个权重 $\alpha$，在两者之间折中：

$$
E(T) = \alpha \sum_{i \in \mathcal P} \rho\left(r_{pl,i}^2\right) + (1-\alpha) \sum_{j \in \mathcal N} \rho\left(\lVert r_{po,j} \rVert^2\right),\qquad
\alpha = \frac{N_{\mathcal P}}{N_{\mathcal P} + N_{\mathcal N}}
$$

$\mathcal P$ 是被判定为平面的点，$\mathcal N$ 是非平面点。下面一步步解释这个式子从哪来、为什么这样设计。

---

## 2. 预备知识：ICP、点到点与点到面

### 2.1 ICP 在做什么

给定当前帧点云（**源点云**，source）和已有地图（**目标点云**，target），求一个刚体变换 $T = (R, t)$，
使源点云变换后与地图尽量重合。ICP（Iterative Closest Point）的做法是反复执行两步：

1. **找对应**：对每个源点，在地图里找最近的点；
2. **求变换**：假设这些对应关系是对的，求让误差最小的 $T$。

对应关系依赖 $T$，$T$ 又依赖对应关系，所以需要迭代直到收敛。

### 2.2 点到点误差

设源点变换后为 $p_i = T s_i$，对应的地图点为 $q_i$：

$$
r_{po,i} = p_i - q_i
$$

这是一个三维向量。它要求两个点**完全重合**。问题在于：激光点是对真实表面的离散采样，
同一面墙在两帧里被采到的位置并不相同，所以即使位姿完全正确，$p_i$ 和 $q_i$ 之间也会有一个采样间距大小的误差。

### 2.3 点到面误差

如果 $q_i$ 附近的地图点构成一个平面，法向量为 $n_i$，那么只惩罚**沿法向的距离**：

$$
r_{pl,i} = n_i^T (p_i - q_i)
$$

这是一个标量。点在平面内滑动不产生误差，因此不受采样位置不同的影响，精度明显更高。
这也是 LOAM、FAST-LIO 等主流方法都以点到面为主的原因。

```mermaid
flowchart LR
    A["点到点：要求 p 与 q 重合<br/>平面内滑动也算误差"] --- B["点到面：只要求 p 落在平面上<br/>平面内滑动不算误差"]
```

---

## 3. 核心问题：点到面在走廊里为什么会失效

### 3.1 直观理解

想象一条沿 $x$ 方向的长走廊，只有两面墙、地面和天花板：

- 墙的法向是 $\pm y$；
- 地面和天花板的法向是 $\pm z$；
- **没有任何平面的法向有 $x$ 分量。**

点到面误差只看法向距离，所以把整帧点云沿 $x$ 平移任意距离，所有点仍然贴在墙上，误差不变。
优化器无法判断沿走廊走了多远，这就是**退化**（degeneracy）。

### 3.2 从数学上看

第 9 节会推出点到面残差对平移的雅可比是 $n_i^T$。高斯-牛顿法的近似海森矩阵中，平移部分为：

$$
H_t = \sum_i w_i\, n_i n_i^T
$$

走廊里所有 $n_i$ 都在 $y$-$z$ 平面内，所以对任意 $v = [1,0,0]^T$ 都有 $n_i^T v = 0$，从而：

$$
v^T H_t v = \sum_i w_i (n_i^T v)^2 = 0
$$

$H_t$ 在 $x$ 方向的特征值为 0，矩阵奇异，这个方向的解不确定。实际中特征值不会精确为 0，
而是很小，于是噪声会被放大，表现为沿走廊方向"跑飞"或"卡住不动"。

### 3.3 点到点为什么能补上

点到点残差对平移的雅可比是单位阵 $I_3$，它对平移的贡献为：

$$
H_t^{po} = \sum_j w_j I_3
$$

只要有点，这个矩阵就是满秩的。走廊里门框、管道、灭火器、墙角等**非平面结构**，用点到点就能提供沿走廊方向的约束。

这就是 GenZ-ICP 的出发点：**平面多时信点到面（精度高），平面少或退化时让点到点兜底（各方向都有约束）。**

---

## 4. 整体流程

```mermaid
flowchart TD
    A[原始点云] --> B["可选：去畸变 DeSkewScan"]
    B --> C["距离裁剪 Preprocess<br/>min_range ~ max_range"]
    C --> D["自适应体素降采样<br/>使点数接近 desired_num_voxelized_points"]
    D --> E["source：配准用<br/>frame_downsample：更新地图用"]
    E --> F["匀速模型预测初值<br/>initial_guess = T_last * ΔT"]
    F --> G["自适应阈值 σ<br/>最大对应距离 3σ, 核参数 σ/3"]
    G --> H{GenZ-ICP 迭代}
    H --> I["找最近邻 + PCA 判定平面/非平面"]
    I --> J["α = 平面点数 / 总点数"]
    J --> K["构建加权正规方程 H dx = -g"]
    K --> L["T ← exp(dx) T"]
    L --> M{收敛?}
    M -- 否 --> I
    M -- 是 --> N["更新自适应阈值<br/>用 frame_downsample 更新局部地图"]
    N --> O[输出位姿]
```

主函数是 `cpp/genz_icp/pipeline/GenZICP.cpp` 的 `RegisterFrame`，每一步都可以在其中找到对应的代码行。
下面按流程顺序逐节讲解。

---

## 5. 预处理与自适应体素降采样

### 5.1 距离裁剪

`Preprocess` 只保留距离在 $(r_{\min}, r_{\max})$ 之间的点：太近的通常是机器人自身，太远的噪声大。

### 5.2 体素降采样

`VoxelDownsample` 把空间划分为边长 $v$ 的立方体，每个体素**只保留第一个落进来的点**（不是取平均）。
体素索引为：

$$
k = \mathrm{trunc}\left(\frac{p}{v}\right)
$$

代码用 `static_cast<int>` 实现，是向零截断，不是向下取整（见第 17 节）。

### 5.3 自适应体素尺寸

不同场景点数差别很大：室内一帧可能只有几千个有效点，室外可能有十几万个。
固定的体素尺寸要么让室内点太少，要么让室外计算太慢。GenZ-ICP 借鉴 LOCUS 2.0，动态调整体素尺寸：

$$
v_k = \mathrm{clamp}\left(v_{k-1} \cdot \frac{N_{tmp}}{N_{desired}},\,0.02,\,2.0\right)
$$

其中 $N_{tmp}$ 是用上一帧尺寸 $v_{k-1}$ 降采样后的点数，$N_{desired}$ 是 `desired_num_voxelized_points`。

推导思路：点数太多（$N_{tmp} > N_{desired}$）就放大体素，太少就缩小。这是一个比例反馈，
每帧修正一次。严格来说点数与 $v$ 不是线性关系（表面上近似与 $v^2$ 成反比），所以它不会一步到位，而是逐帧逼近。

### 5.4 两套降采样结果

```cpp
const auto frame_downsample = VoxelDownsample(frame, std::max(adaptive_voxel_size * 0.5, 0.02)); // 更新地图
const auto source = VoxelDownsample(frame_downsample, adaptive_voxel_size * 1.0);                  // 配准
```

- `source` 用尺寸 $v$，点更少，用于配准，控制计算量；
- `frame_downsample` 用尺寸 $0.5v$，点更密，用于更新地图，让地图保留更多细节。

---

## 6. 运动预测与去畸变

### 6.1 匀速模型预测

设已估计的最近两帧位姿为 $T_{k-2}$、$T_{k-1}$，假设帧间运动不变：

$$
\Delta T = T_{k-2}^{-1}\,T_{k-1},\qquad T_k^{init} = T_{k-1}\,\Delta T
$$

对应 `GetPredictionModel()` 和 `initial_guess = last_pose * prediction`。ICP 只在初值附近收敛，
好的初值能减少迭代次数、避免陷入错误的局部最优。

### 6.2 去畸变（可选，`deskew`）

机械式激光雷达扫一圈约需 0.1 s，期间机器人在运动，同一帧内不同点是在不同位姿下测得的，点云会"扭曲"。
`DeSkewScan` 同样用匀速假设修正：把帧内时间归一化到 $[0,1]$，以帧中间时刻 $0.5$ 为参考：

$$
\xi = \log\left(T_{k-2}^{-1}\,T_{k-1}\right),\qquad p_i' = \exp\left((\tau_i - 0.5)\,\xi\right) p_i
$$

$\xi \in \mathbb R^6$ 是一帧内运动的李代数表示，乘以时间比例再取指数，就得到该点时刻相对于中间时刻的位姿。

官方调参指南建议：手持设备、四足机器人这类运动慢或运动剧烈的平台，关闭去畸变；
KITTI 这类高速平稳的车载平台，开启去畸变。原因是匀速假设在剧烈运动时不成立，修正反而会出错。

---

## 7. 局部地图：体素哈希表

`VoxelHashMap` 是一个以体素整数坐标为键的哈希表（`tsl::robin_map`），每个体素存最多 `max_points_per_voxel` 个点。

| 设计 | 作用 |
| --- | --- |
| 哈希表而不是 KD 树 | 插入、删除都是 $O(1)$，不用每帧重建 |
| 每个体素限制点数 | 控制地图密度和邻域搜索成本 |
| 只在 27 邻域内搜索 | 最近邻搜索成本固定，与地图大小无关 |
| 删除远处体素 | 只保留 `map_cleanup_radius` 范围内的地图，内存有上界 |

哈希函数是经典的空间哈希（Teschner 等，2003）：

$$
h(k) = \left(k_x \cdot 73856093 \oplus k_y \cdot 19349663 \oplus k_z \cdot 83492791\right) \bmod 2^{20}
$$

注意：地图的体素尺寸 `voxel_size` 是**固定**的，不随第 5.3 节的自适应尺寸变化。

---

## 8. 对应点搜索与平面判定

这一步在 `VoxelHashMap::GetCorrespondences` 中，是 GenZ-ICP 相对 KISS-ICP 改动最大的地方。
对每个源点 $p$：

### 8.1 找最近邻并收集邻域

`GetClosestNeighbor` 遍历 $p$ 所在体素及其周围共 27 个体素：

- 找到距离最近的地图点 $q$；
- 同时累加所有邻域点的和与外积，用于计算协方差。

若最近距离超过最大对应距离 $d_{\max} = 3\sigma$（第 13 节），丢弃这个点。

### 8.2 协方差与 PCA

设邻域有 $m$ 个点 $x_1, \dots, x_m$，均值和协方差为：

$$
\mu = \frac{1}{m}\sum_l x_l,\qquad
C = \frac{1}{m}\sum_l (x_l-\mu)(x_l-\mu)^T = \frac{1}{m}\sum_l x_l x_l^T - \mu\mu^T
$$

代码用右边这种形式（`covariance /= n; covariance -= centroid * centroid^T`），一次遍历就能算完。

对 $C$ 做特征分解，特征值从大到小为 $\lambda_1 \ge \lambda_2 \ge \lambda_3 \ge 0$，对应特征向量 $e_1, e_2, e_3$。

**几何意义**：特征值是点云在对应方向上的方差。

- 平面：在面内两个方向分布广（$\lambda_1, \lambda_2$ 大），法向几乎没有分布（$\lambda_3 \approx 0$）；
- 直线：只有一个方向分布广（$\lambda_1$ 大，$\lambda_2, \lambda_3$ 小）；
- 散乱点：三个方向都差不多。

**为什么法向是最小特征值的特征向量？** 平面拟合要找一个方向 $n$（$\lVert n \rVert = 1$），使点到平面的距离平方和最小：

$$
\min_{\lVert n \rVert=1} \frac{1}{m}\sum_l \left(n^T(x_l-\mu)\right)^2 = \min_{\lVert n \rVert=1} n^T C n
$$

由瑞利商的性质，$n^T C n$ 在单位球面上的最小值就是 $\lambda_3$，在 $n = e_3$ 处取到。

### 8.3 平面判定

用**表面变化度**（surface variation）判断是否为平面：

$$
\kappa = \frac{\lambda_3}{\lambda_1+\lambda_2+\lambda_3} \lt \tau_{plane}
$$

$\tau_{plane}$ 是 `planarity_threshold`。$\kappa$ 的取值范围是 $[0, 1/3]$：理想平面为 0，各向同性的散乱点为 $1/3$。
除以特征值之和是为了归一化，让判据与邻域大小无关。

### 8.4 分类结果

| 情况 | 分类 | 保存内容 |
| --- | --- | --- |
| 邻域点数 $m \ge 5$ 且 $\kappa < \tau_{plane}$ | 平面点 | $p$、最近点 $q$、法向 $n$ |
| 邻域点数 $m \ge 5$ 且 $\kappa \ge \tau_{plane}$ | 非平面点 | $p$、最近点 $q$ |
| 邻域点数 $m < 5$ | 非平面点 | $p$、最近点 $q$ |

点太少时协方差不可靠，干脆当作非平面点处理。注意平面点的残差仍以**最近点** $q$ 作为平面上的一点，而不是邻域均值 $\mu$。

这一步用 TBB 的 `parallel_reduce` 并行处理所有源点，最后合并结果并统计两类点数 $N_{\mathcal P}$、$N_{\mathcal N}$。

---

## 9. 两种残差与雅可比推导

### 9.1 扰动模型

每次迭代中，源点已经用当前估计变换到地图坐标系，记为 $p$。求一个小的增量变换 $\exp(\delta)$ 作用在**左边**：

$$
p' = \exp(\delta)\, p,\qquad \delta = \left[\,\delta t^T \quad \delta\theta^T\,\right]^T \in \mathbb R^6
$$

Sophus 的 `SE3d::exp` 约定前 3 维是平移、后 3 维是旋转，代码中雅可比的列顺序与之一致。

一阶近似：

$$
p' \approx p + \delta\theta \times p + \delta t = p - [p]_\times\,\delta\theta + \delta t
$$

这里用到了叉乘的反对称性 $\delta\theta \times p = -p \times \delta\theta = -[p]_\times\,\delta\theta$，其中 $[p]_\times$ 是 $p$ 的反对称矩阵。于是：

$$
\frac{\partial p'}{\partial \delta} = \left[\, I_3 \quad -[p]_\times \,\right]
$$

### 9.2 点到点

$$
r_{po} = p - q,\qquad J_{po} = \frac{\partial r_{po}}{\partial \delta} = \left[\, I_3 \quad -[p]_\times \,\right]
$$

代码：

```cpp
const Eigen::Vector3d r_non_planar = src_non_planar[i] - tgt_non_planar[i];
J_non_planar.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
J_non_planar.block<3, 3>(0, 3) = -1.0 * Sophus::SO3d::hat(src_non_planar[i]);
```

### 9.3 点到面

$$
r_{pl} = n^T(p - q),\qquad J_{pl} = n^T \left[\, I_3 \quad -[p]_\times \,\right] = \left[\, n^T \quad -n^T[p]_\times \,\right]
$$

化简旋转部分：对任意向量 $v$，

$$
n^T [p]_\times v = n \cdot (p \times v) = v \cdot (n \times p)
$$

所以 $-n^T[p]_\times = -(n \times p)^T = (p \times n)^T$，最终：

$$
J_{pl} = \left[\, n^T \quad (p \times n)^T \,\right]
$$

代码：

```cpp
double r_planar = (src_planar[i] - tgt_planar[i]).dot(normals[i]);
J_planar.block<1, 3>(0, 0) = normals[i].transpose();
J_planar.block<1, 3>(0, 3) = (src_planar[i].cross(normals[i])).transpose();
```

**物理意义**：平移部分 $n^T$ 说明只有沿法向的平移影响误差，这正是第 3 节退化分析的来源；
旋转部分 $p \times n$ 是"力臂乘以法向"，类似力矩。点离原点越远，对旋转的约束越强。

---

## 10. 自适应权重 $\alpha$：GenZ-ICP 的核心

### 10.1 定义

每次迭代都重新计算：

$$
\alpha = \frac{N_{\mathcal P}}{N_{\mathcal P} + N_{\mathcal N}}
$$

```cpp
double alpha = static_cast<double>(planar_count) / static_cast<double>(planar_count + non_planar_count);
```

点到面项整体乘以 $\alpha$，点到点项整体乘以 $1-\alpha$。

### 10.2 直观解释

| 场景 | 平面点占比 | $\alpha$ | 主导项 |
| --- | --- | --- | --- |
| 室内、城市（结构化） | 高 | 接近 1 | 点到面，追求精度 |
| 森林、草地、乱石（非结构化） | 低 | 接近 0 | 点到点，保证可用 |
| 走廊（结构化但退化） | 高 | 接近 1 | 点到面为主，但点到点负责退化方向 |

终端可视化（`VisualizeStatus`）会实时画出 $\alpha$ 在 "Unstructured ←→ Structured" 之间的位置。

### 10.3 为什么在走廊里 $\alpha$ 接近 1 也不会退化

这是理解 GenZ-ICP 最关键的一点。加权后的近似海森矩阵为：

$$
H = \alpha \sum_{i\in\mathcal P} w_i J_{pl,i}^T J_{pl,i} + (1-\alpha) \sum_{j\in\mathcal N} w_j J_{po,j}^T J_{po,j} = \alpha H_{pl} + (1-\alpha) H_{po}
$$

梯度也有同样的结构：$g = \alpha g_{pl} + (1-\alpha) g_{po}$。

在退化方向 $v$（例如走廊方向）上，$H_{pl}$ 没有贡献：$H_{pl}v \approx 0$，$v^T g_{pl} \approx 0$。
如果退化方向与其他方向近似解耦，沿 $v$ 的更新量大约为：

$$
\delta_v \approx -\frac{v^T g}{v^T H v} = -\frac{(1-\alpha)\, v^T g_{po}}{(1-\alpha)\, v^T H_{po} v} = -\frac{v^T g_{po}}{v^T H_{po} v}
$$

**$(1-\alpha)$ 被约掉了。** 也就是说，只要 $\alpha < 1$（至少有一个非平面点），
退化方向的解就完全由点到点项决定，与它的权重大小无关。而在非退化方向上，
点到面项的权重 $\alpha$ 大，主导结果，保持高精度。

这就是"自适应加权"能同时兼顾精度和鲁棒性的原因：**各方向自动由能约束它的那一类残差来决定。**

> 这是简化分析，实际中各方向会耦合，但结论在定性上成立。若完全没有非平面点（$\alpha = 1$），退化问题依然存在。

### 10.4 一个容易忽略的细节：组权重与点数平方成正比

$\alpha$ 是乘在**每个点**上的，所以两组的总权重分别为：

$$
\alpha N_{\mathcal P} = \frac{N_{\mathcal P}^2}{N},\qquad (1-\alpha) N_{\mathcal N} = \frac{N_{\mathcal N}^2}{N},\qquad N = N_{\mathcal P}+N_{\mathcal N}
$$

与不加权时（总权重正比于 $N_{\mathcal P}$、$N_{\mathcal N}$）相比，这种加权会**放大多数派**：平面点占 80% 时，
两组总权重之比从 4:1 变成 16:1。它让占主导的那类结构说了算，同时少数派仍保留非零权重来约束退化方向。

---

## 11. 鲁棒核：Geman-McClure

### 11.1 为什么需要

最近邻对应里总有错的（动态物体、遮挡、初值偏差），残差可能很大。最小二乘对大残差极其敏感，
所以给每个残差乘一个随残差增大而减小的权重 $w$。

### 11.2 权重公式

代码：

```cpp
auto Weight = [&](double residual_squared) {
    return kernel_squared / square(kernel + residual_squared);
};
```

即：

$$
w(r) = \frac{\kappa^2}{(\kappa + r^2)^2}
$$

其中 $\kappa$ 为 `kernel`，即 $\sigma/3$。点到面用 $r^2 = r_{pl}^2$，点到点用 $r^2 = \lVert r_{po} \rVert^2$。

### 11.3 推导：它对应哪个代价函数

迭代重加权最小二乘（IRLS）中，若代价为 $\rho(r)$，则权重为 $w(r) = \rho'(r)/r$。取 Geman-McClure 核：

$$
\rho(r) = \frac{\kappa}{2}\cdot\frac{r^2}{\kappa + r^2}
$$

求导：

$$
\rho'(r) = \frac{\kappa}{2}\cdot\frac{2r(\kappa+r^2) - r^2\cdot 2r}{(\kappa+r^2)^2} = \frac{\kappa^2\, r}{(\kappa+r^2)^2}
$$

于是：

$$
w(r) = \frac{\rho'(r)}{r} = \frac{\kappa^2}{(\kappa+r^2)^2}
$$

与代码一致。

### 11.4 性质

- $r \to 0$ 时 $w \to 1$，小残差按普通最小二乘处理；
- $r^2 \gg \kappa$ 时 $w \approx \kappa^2 / r^4$，快速趋于 0；
- $\rho(r)$ 有上界 $\kappa/2$，单个外点对代价的贡献有限，这比 Huber 核（线性增长）更"狠"。

代价是 Geman-McClure 非凸，需要较好的初值，这由第 6 节的匀速预测保证。

---

## 12. 高斯-牛顿求解与位姿更新

### 12.1 正规方程推导

固定当前对应关系和权重，把残差在 $\delta = 0$ 处线性化：$r(\delta) \approx r + J\delta$。代价为：

$$
E(\delta) = \alpha\sum_i w_i\left(r_i + J_i\delta\right)^2 + (1-\alpha)\sum_j w_j\left\lVert r_j + J_j\delta \right\rVert^2
$$

对 $\delta$ 求导并令其为 0：

$$
\left(\alpha\sum_i w_i J_i^T J_i + (1-\alpha)\sum_j w_j J_j^T J_j\right)\delta = -\left(\alpha\sum_i w_i J_i^T r_i + (1-\alpha)\sum_j w_j J_j^T r_j\right)
$$

记为 $H\delta = -g$。代码里 `JTJ` 就是 $H$，`JTr` 就是 $g$：

```cpp
JTJ_private.noalias() += alpha * J_planar.transpose() * w_planar * J_planar;
JTr_private.noalias() += alpha * J_planar.transpose() * w_planar * r_planar;
...
const Eigen::Vector6d dx = JTJ.ldlt().solve(-JTr);
```

$H$ 是 $6\times 6$ 对称半正定矩阵，用 LDLT 分解求解，速度快且数值稳定。

### 12.2 位姿更新

```cpp
const Sophus::SE3d estimation = Sophus::SE3d::exp(dx);
TransformPoints(estimation, source);   // 源点直接更新，下次迭代不用重新变换
T_icp = estimation * T_icp;            // 累积增量
...
return T_icp * initial_guess;          // 最终位姿
```

因为扰动加在左边（第 9.1 节），增量也左乘：$T \leftarrow \exp(\delta)\,T$。

### 12.3 收敛条件

满足任一条件即停止：

- $\lVert \delta \rVert <$ `convergence_criterion`（默认 $10^{-4}$）；
- 达到 `max_num_iterations`。

注意：**每次迭代都重新找对应点、重新判定平面、重新计算 $\alpha$**，这就是 ICP 中 "Iterative" 的含义。

---

## 13. 自适应阈值

最大对应距离和核参数不是手动设的，而是由**运动预测的误差**自动决定。这部分来自 KISS-ICP，代码在 `core/Threshold.cpp`。

### 13.1 预测误差

每帧配准后，比较预测初值和最终结果的差：

$$
\Delta T = \left(T_k^{init}\right)^{-1} T_k = (\Delta R, \Delta t)
$$

把它换算成"一个点最多会被移动多远"。设 $\Delta R$ 的转角为 $\theta$，距离为 $r_{\max}$ 的点绕原点转 $\theta$，移动的弦长为：

$$
\delta_{rot} = 2\,r_{\max}\sin\frac{\theta}{2}
$$

加上平移的影响，得到误差上界：

$$
\delta_k = \lVert \Delta t \rVert + 2\,r_{\max}\sin\frac{\theta}{2}
$$

### 13.2 阈值

只统计 $\delta_k >$ `min_motion_th` 的帧（排除静止时的噪声），取均方根：

$$
\sigma = \sqrt{\frac{1}{M}\sum_{k=1}^{M}\delta_k^2}
$$

然后：

- 最大对应距离 $d_{\max} = 3\sigma$：距离超过 3 倍标准差的对应视为错误；
- 核参数 $\kappa = \sigma/3$。

机器人还没移动足够距离（$5\times$`min_motion_th`）之前，使用 `initial_threshold`。

**直观理解**：如果匀速预测一直很准，$\sigma$ 就小，搜索范围收紧，外点更少；
如果运动剧烈、预测不准，$\sigma$ 变大，搜索范围放宽，避免找不到正确对应。

---

## 14. 地图更新

```cpp
local_map_.Update(frame_downsample, new_pose);
```

1. 用估计出的位姿把 `frame_downsample` 变换到世界系；
2. `AddPoints`：逐点放入体素，体素已满就丢弃新点；
3. `RemovePointsFarFromLocation`：删除距当前位置超过 `map_cleanup_radius` 的体素（以体素中第一个点为准）。

由于体素满了之后不再接收新点，地图里保留的是**最早**观测到的点，这有助于减少漂移在地图中的累积。

---

## 15. 参数与调参

| 参数 | 默认值 | 作用 | 调参建议 |
| --- | --- | --- | --- |
| `voxel_size` | 0.25 / 0.6 | 地图体素尺寸 | 室内小、室外大 |
| `max_points_per_voxel` | 1 / 3 | 每个体素最多点数 | 室内小、室外大 |
| `planarity_threshold` | 0.2 | 平面判定阈值 $\tau_{plane}$ | 室内偏大，室外偏小 |
| `desired_num_voxelized_points` | 2000 / 3000 | 配准点数目标 | 太大吃 CPU，太小不准 |
| `max_num_iterations` | 100 | 最大迭代次数 | 越大越准越慢 |
| `convergence_criterion` | 1e-4 | 收敛阈值 | 一般不改 |
| `initial_threshold` | 2.0 | 初始最大对应距离相关的 $\sigma$ | 起步运动快时调大 |
| `min_motion_th` | 0.1 | 统计阈值时的最小运动量 | 一般不改 |
| `map_cleanup_radius` | 300 / `max_range` | 局部地图半径 | 回访区域大时调大，但建议小于 300 |
| `deskew` | false | 去畸变 | 车载开，手持、四足关 |

`planarity_threshold` 的调参逻辑值得理解：室内常用较小的 `max_points_per_voxel`，邻域点少，
协方差估计噪声大，真实平面的 $\kappa$ 也会偏大，所以要调高阈值，避免把真平面误判为非平面；
室外邻域点多，估计可靠，可以用更严格（更小）的阈值。

预置配置在 `ros/config/` 下，例如 `long_corridor.yaml`、`outdoor.yaml`；完整说明见 `ros/config/parameter_tuning_guide.md`。

---

## 16. 与 KISS-ICP、kilo-map 前端的对比

| 方面 | KISS-ICP | GenZ-ICP | kilo-map 前端 |
| --- | --- | --- | --- |
| 传感器 | 纯激光 | 纯激光 | 激光 + IMU（+ 腿式运动学） |
| 残差 | 只有点到点 | 点到面 + 点到点，自适应加权 | 点到面 + NDT（高斯体素） |
| 状态估计 | ICP 高斯-牛顿 | ICP 高斯-牛顿 | 两阶段迭代 ESKF |
| 初值 | 匀速模型 | 匀速模型 | IMU 积分 |
| 退化处理 | 点到点天然无退化，但精度受限 | $\alpha$ 自动折中 | 依赖 IMU 先验约束退化方向 |
| 地图 | 体素哈希，只存点 | 体素哈希，查询时现场算协方差 | 高斯体素，存均值和协方差 |

从对比中可以看到两种处理退化的思路：

- GenZ-ICP：**在激光内部找补**，用非平面结构的点到点残差约束退化方向；
- kilo-map / FAST-LIO 类：**引入其他传感器**，用 IMU 预测作为先验，退化方向由先验约束。

两者可以结合：在 ESKF 的观测更新中同样可以混合点到面和点到点残差，并按类似 $\alpha$ 的方式加权。

---

## 17. 实现细节与局限

### 17.1 值得注意的代码细节

1. **体素索引向零截断**：`static_cast<int>(x / v)` 把 $(-v, v)$ 都映射到 0，原点附近的体素实际宽度是 $2v$。
   这是继承自 KISS-ICP 的写法，降采样和地图使用同一规则，所以不影响一致性，但原点附近会略稀疏。
2. **`static double voxel_size`**：自适应体素尺寸存在函数内的静态变量里，同一进程中多个 `GenZICP` 实例会互相影响。
3. **核参数的量纲**：权重公式 $\kappa^2/(\kappa+r^2)^2$ 中 $\kappa$（米）直接与 $r^2$（平方米）相加，量纲上并不一致，
   实际上 $\kappa$ 扮演的是"平方尺度"的角色。这同样继承自 KISS-ICP，用 $\sigma/3$ 作为经验值效果良好。
4. **协方差在查询时计算**：每个源点每次迭代都要遍历 27 个体素算协方差并做特征分解，这是 GenZ-ICP 比 KISS-ICP 慢的主要原因。
   `max_points_per_voxel` 越大，邻域点越多，越慢。
5. **平面残差使用最近点而非均值**：平面经过最近点 $q$ 而不是邻域质心 $\mu$，实现简单，但最近点本身的噪声会进入残差。
6. **对应点每次迭代重新分类**：一个点在不同迭代中可能在平面、非平面之间切换，$\alpha$ 也随之变化。

### 17.2 算法局限

- **纯激光，无回环**：长时间运行仍会累积漂移；
- **匀速模型**：剧烈加减速、急转时初值差，可能收敛到错误位置；
- **完全无特征的退化**：如果走廊里连非平面结构都没有（光滑的管道、隧道），点到点也无能为力，只能依靠 IMU 等其他传感器；
- **$\alpha$ 是全局标量**：它只反映平面点的比例，不直接分析海森矩阵哪个方向退化。
  更精细的方法（如 X-ICP、退化感知 ICP）会对 $H$ 做特征分解，针对具体方向处理。

---

## 18. 练习题

1. **推导**：证明表面变化度 $\kappa = \lambda_3/(\lambda_1+\lambda_2+\lambda_3)$ 的取值范围是 $[0, 1/3]$。
2. **推导**：一个点 $p = [10, 0, 0]^T$，平面法向 $n = [0, 1, 0]^T$，写出 $J_{pl}$。绕哪个轴的旋转对这个残差影响最大？
3. **计算**：一帧中有 900 个平面点、100 个非平面点。求 $\alpha$，以及两组的总权重之比。
4. **思考**：在第 10.3 节的分析中，如果 $N_{\mathcal N} = 0$，会发生什么？代码会出什么问题？
5. **思考**：为什么最大对应距离取 $3\sigma$、核参数取 $\sigma/3$，而不是都取 $\sigma$？
6. **代码**：在 `Registration.cpp` 中打印每次迭代 $H$ 的最小特征值和对应特征向量，在走廊数据上验证第 3 节的退化分析。

**参考答案**：

1. 特征值非负，所以 $\kappa \ge 0$，理想平面 $\lambda_3 = 0$ 时取等号。又因 $\lambda_3$ 是最小的，$\lambda_3 \le \frac{1}{3}(\lambda_1+\lambda_2+\lambda_3)$，三者相等时取等号。
2. $p \times n = [10,0,0]^T \times [0,1,0]^T = [0, 0, 10]^T$，所以 $J_{pl} = [\,0,\,1,\,0,\,0,\,0,\,10\,]$。
   旋转部分只有 $z$ 分量非零，绕 $z$ 轴旋转影响最大：点在 $x$ 方向 10 m 处，绕 $z$ 转动会让它沿 $y$（法向）移动。
3. $\alpha = 0.9$。总权重之比为 $900^2 : 100^2 = 81 : 1$，而不加权时是 $9 : 1$。
4. $\alpha = 1$，点到点项完全消失，退化方向重新变成奇异，与纯点到面 ICP 相同。代码中 LDLT 不会报错，但解在退化方向上会不稳定。
   另外如果两类点都为 0（例如地图为空或全部超出距离），$\alpha$ 会出现 $0/0$，变成 NaN。不过地图为空时 `RegisterFrame` 会提前返回，
   全部点超出 $d_{\max}$ 的情况在代码里没有专门处理。
5. $3\sigma$ 是"宽进"：按高斯分布，正确对应的误差绝大部分落在 $3\sigma$ 内，避免误删正确对应。
   $\sigma/3$ 是"严判"：在保留下来的对应中，残差超过 $\sigma/3$ 左右就开始明显降权，让少量较大的残差不主导结果。
6. 提示：用 `Eigen::SelfAdjointEigenSolver<Eigen::Matrix6d>` 分解 `JTJ`；分别在 $\alpha$ 固定为 1 和使用自适应 $\alpha$ 时对比最小特征值。

---

## 附录：推荐源码阅读顺序

1. `cpp/genz_icp/pipeline/GenZICP.cpp`：主流程，先看全貌；
2. `cpp/genz_icp/core/Preprocessing.cpp`：裁剪与降采样；
3. `cpp/genz_icp/core/VoxelHashMap.cpp`：`GetClosestNeighbor`、`DeterminePlanarity`、`GetCorrespondences`，对照第 7、8 节；
4. `cpp/genz_icp/core/Registration.cpp`：`BuildLinearSystem` 与 `RegisterFrame`，对照第 9 至 12 节，这是核心；
5. `cpp/genz_icp/core/Threshold.cpp`：自适应阈值，对照第 13 节；
6. `cpp/genz_icp/core/Deskew.cpp`：去畸变；
7. `ros/ros2/OdometryServer.cpp`：ROS 2 封装，了解输入输出话题；
8. `ros/config/parameter_tuning_guide.md`：官方调参指南。
