# Genshin SLAM 融合定位推导

---

## Phase 1: 坐标系定义与变换链

### 1.1 坐标系

| 符号 | 名称 | 说明 |
|------|------|------|
| W | 世界坐标系 | 游戏世界大地坐标系，右手系，Y-UP |
| C | 相机坐标系 | 单目相机光心，Z 向前，X 向右，Y 向下（OpenCV 惯例） |
| M | 角色/小地图坐标系 | 角色根骨骼坐标系，原点在角色脚底，朝向与游戏朝向一致 |

### 1.2 变换定义

$$
T_{cw} \in SE(3) \quad \text{相机位姿：C $\to$ W，6DOF，待估计}
$$

$$
T_{mc} \in SE(3) \quad \text{外参：M $\to$ C，6DOF，待估计}
$$

合成变换（角色在世界系下的位姿）：

$$
T_{mw} = T_{cw} \circ T_{mc} = T_{cw} \cdot T_{mc} \in SE(3)
$$

参数化方式：

$$
T = \begin{bmatrix} R & t \\ 0^\top & 1 \end{bmatrix}, \quad
R \in SO(3),\ t \in \mathbb{R}^3
$$

### 1.3 小地图观测

小地图提供角色在 **W 系** 的 2D 位姿观测：

$$
s = \begin{bmatrix} x_w \\ z_w \\ \theta_w \end{bmatrix} \in \mathbb{R}^3
$$

其中 $(x_w, z_w)$ 是水平位置（忽略 Y 轴高度），$\theta_w$ 是偏航角。

从 $T_{mw}$ 提取观测值：

$$
T_{mw} = \begin{bmatrix} R_{mw} & t_{mw} \\ 0^\top & 1 \end{bmatrix}, \quad
R_{mw} = \begin{bmatrix} R_{00} & R_{01} & R_{02} \\ R_{10} & R_{11} & R_{12} \\ R_{20} & R_{21} & R_{22} \end{bmatrix}
$$

$$
x_w = t_{mw}[0], \quad z_w = t_{mw}[2], \quad
\theta_w = \text{atan2}(R_{02}, R_{22})
$$

其中 $R_{02}, R_{22}$ 是局部前向轴 $+Z$ 经 $R_{mw}$ 旋到世界系后的 X/Z 分量，即
$\theta_w = \text{atan2}(f_x, f_z)$，$f = R_{mw} e_z$。该定义与
`types.h`、EKF、图优化及测试代码中的 `atan2(R(0,2), R(2,2))` 完全一致。
当角色前向接近世界 $\pm Y$ 轴时 $R_{02}^2 + R_{22}^2 \approx 0$，yaw 退化。

### 1.4 针孔投影模型

相机内参矩阵 $K$（已标定，已知）：

$$
K = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}
$$

3D 点 $P_w \in \mathbb{R}^3$ 投影到像素 $p \in \mathbb{R}^2$：

$$
p' = K \cdot (R_{cw} \cdot P_w + t_{cw}), \quad
p = \begin{bmatrix} p'_x / p'_z \\ p'_y / p'_z \end{bmatrix}
$$

---

## Phase 2: EKF 版本

### 2.1 状态向量

采用 **误差状态 EKF（ES-EKF）** 处理 $SE(3)$ 状态。

**名义状态**（确定性部分）：

$$
x_{\text{nom}} = \{ T_{cw},\ T_{mc} \}
$$

**误差状态**（扰动部分，用于协方差传播）：

$$
\delta x = \begin{bmatrix} \delta\xi_{cw} \\ \delta\xi_{mc} \end{bmatrix} \in \mathbb{R}^{12}
$$

其中 $\delta\xi \in \mathfrak{se}(3) \cong \mathbb{R}^6$ 是右乘扰动：

$$
\delta\xi = \begin{bmatrix} \delta\rho \\ \delta\phi \end{bmatrix},\quad
\delta\rho \in \mathbb{R}^3 \ (\text{平移}),\quad
\delta\phi \in \mathbb{R}^3 \ (\text{旋转})
$$

**真实状态与名义状态的关系（右乘扰动约定）：**

$$
T_{cw} = T_{cw,\text{nom}} \cdot \exp(\delta\xi_{cw}^\wedge)
$$
$$
T_{mc} = T_{mc,\text{nom}} \cdot \exp(\delta\xi_{mc}^\wedge)
$$

其中 $\exp(\cdot^\wedge): \mathbb{R}^6 \to SE(3)$ 是李指数映射，$(\cdot)^\wedge: \mathbb{R}^6 \to \mathfrak{se}(3)$ 是反对称矩阵。

### 2.2 运动模型

**相机位姿传播（VO 驱动）：**

视觉里程计在 $[k, k+1]$ 间隔内给出相对运动测量 $\Delta T_{k} \in SE(3)$：

$$
T_{cw,k+1} = T_{cw,k} \cdot \Delta T_k
$$

名义状态直接更新：

$$
T_{cw,\text{nom},k+1} = T_{cw,\text{nom},k} \cdot \Delta T_k
$$

**外参传播（随机游走）：**

外参在短时间内视为固定，但缓慢变化以吸收标定漂移：

$$
T_{mc,k+1} = T_{mc,k} \cdot \exp(w_k^\wedge), \quad w_k \sim \mathcal{N}(0, Q_{mc})
$$

名义状态保持不变：

$$
T_{mc,\text{nom},k+1} = T_{mc,\text{nom},k}
$$

**误差状态协方差传播：**

$$
P_{k+1|k} = F_k \cdot P_{k|k} \cdot F_k^\top + Q_k
$$

其中 $F_k$ 是误差状态转移矩阵，$Q_k$ 是过程噪声。

对于 $T_{cw}$ 的误差状态，VO 测量 $\Delta T_k$ 的噪声会通过：

$$
\delta\xi_{cw,k+1} = \text{Ad}(\Delta T_k^{-1}) \cdot \delta\xi_{cw,k} + \text{噪声项}
$$

对于 $T_{mc}$ 的误差状态：

$$
\delta\xi_{mc,k+1} = \delta\xi_{mc,k} + w_k
$$

所以：

$$
F_k = \begin{bmatrix} \text{Ad}(\Delta T_k^{-1}) & 0_{6\times6} \\ 0_{6\times6} & I_6 \end{bmatrix} \in \mathbb{R}^{12\times12}
$$

其中 $\text{Ad}(T) \in \mathbb{R}^{6\times6}$ 是 $SE(3)$ 的伴随矩阵：

$$
\text{Ad}(T) = \begin{bmatrix} R & t^\wedge R \\ 0 & R \end{bmatrix}
$$

### 2.3 观测模型

小地图观测 $s_k = [x_w, z_w, \theta_w]^\top$ 与状态的关系：

$$
T_{mw,k} = T_{cw,k} \cdot T_{mc,k}
$$

观测函数 $h: SE(3) \times SE(3) \to \mathbb{R}^3$：

$$
h(T_{cw}, T_{mc}) = 
\begin{bmatrix}
t_{mw}[0] \\
t_{mw}[2] \\
\text{atan2}(R_{mw}[0,2], R_{mw}[2,2])
\end{bmatrix}
$$

其中 $T_{mw} = T_{cw} T_{mc}$。

**残差：**

$$
r_k = s_k - h(T_{cw,k}, T_{mc,k}) \in \mathbb{R}^3
$$

**观测雅可比（关键部分）：**

需要计算 $H = \frac{\partial h}{\partial \delta x}\big|_{0}$，即关于误差状态的导数。

对 $T_{cw}$ 右乘扰动 $\delta\xi_{cw}$：

$$
T_{cw}' = T_{cw} \exp(\delta\xi_{cw}^\wedge)
$$
$$
T_{mw}' = T_{cw}' T_{mc} = T_{cw} \exp(\delta\xi_{cw}^\wedge) T_{mc}
$$

利用恒等式 $T^{-1} \exp(\xi^\wedge) T = \exp((\text{Ad}(T^{-1})\xi)^\wedge)$：

$$
T_{mw}' = T_{cw} T_{mc} \cdot T_{mc}^{-1} \exp(\delta\xi_{cw}^\wedge) T_{mc}
= \tilde{T} \cdot \exp((\text{Ad}(T_{mc}^{-1}) \cdot \delta\xi_{cw})^\wedge)
$$

其中 $\tilde{T} = T_{cw} \cdot T_{mc}$。所以 $\delta\xi_{cw}$ 通过 $\text{Ad}(T_{mc}^{-1})$ 映射到 $T_{mw}$ 的右端扰动。

对 $T_{mc}$ 右乘扰动 $\delta\xi_{mc}$：

$$
T_{mc}' = T_{mc} \exp(\delta\xi_{mc}^\wedge)
$$
$$
T_{mw}' = T_{cw} T_{mc} \exp(\delta\xi_{mc}^\wedge) = \tilde{T} \exp(\delta\xi_{mc}^\wedge)
$$

$\delta\xi_{mc}$ 直接映射到 $T_{mw}$ 的右端扰动。

**统一扰动表达：**

$$
T_{mw}(\delta x) = \tilde{T} \cdot \exp\left(\left(J_{mw} \cdot \delta x\right)^\wedge\right)
$$

其中：

$$
J_{mw} = \begin{bmatrix} \text{Ad}(T_{mc}^{-1}) & I_6 \end{bmatrix} \in \mathbb{R}^{6\times12}
$$

**提取观测的雅可比：**

观测函数 $h$ 提取 $T_{mw}$ 的 $[x, z, \theta]$ 分量。令 $T_{mw} = [R|t]$，则：

$$
h(T_{mw}) = \begin{bmatrix} t_0 \\ t_2 \\ \text{atan2}(R_{02}, R_{22}) \end{bmatrix}
$$

记前向向量 $f = R e_z = [R_{02}, R_{12}, R_{22}]^\top$，
$d^2 = R_{02}^2 + R_{22}^2$。对 $T_{mw}$ 右乘扰动
$\delta\xi_{mw} = [\delta\rho,\ \delta\phi]^\top$：

- 平移：$\delta t = R\,\delta\rho$，故 $x,z$ 对 $\delta\rho$ 的雅可比分别是 $R$ 的第 0、2 行；
- 旋转：$R' = R \exp(\delta\phi^\wedge)$，
  $f' \approx f - R [e_z]_\times \delta\phi$，
  且 $\partial\theta/\partial f = [R_{22}/d^2,\ 0,\ -R_{02}/d^2]$，
  因此

$$
\frac{\partial h}{\partial \delta\xi_{mw}}=
\begin{bmatrix}
R_{00} & R_{01} & R_{02} & 0 & 0 & 0 \\
R_{20} & R_{21} & R_{22} & 0 & 0 & 0 \\
0 & 0 & 0 & \frac{R_{02}R_{21}-R_{22}R_{01}}{d^2} &
\frac{R_{22}R_{00}-R_{02}R_{20}}{d^2} & 0
\end{bmatrix}_{3\times6}
$$

**最终观测雅可比矩阵：**

$$
H_k = \frac{\partial h}{\partial \delta x} = \frac{\partial h}{\partial \delta\xi_{mw}} \cdot J_{mw} \in \mathbb{R}^{3\times12}
$$

残差定义为 $r = s - h$，所以观测对残差的雅可比带负号：
$\partial r/\partial \delta\xi_{cw} = -\frac{\partial h}{\partial \delta\xi_{mw}}\text{Ad}(T_{mc}^{-1})$，
$\partial r/\partial \delta\xi_{mc} = -\frac{\partial h}{\partial \delta\xi_{mw}}$。
EKF 实现中采用带角度归一化的前向数值微分，图优化测试中的解析雅可比
与数值雅可比误差 $<10^{-5}$。

### 2.4 EKF 更新步骤

**卡尔曼增益：**

$$
K_k = P_{k|k-1} H_k^\top (H_k P_{k|k-1} H_k^\top + R_k)^{-1}
$$

实现中不显式求逆：对对称正定矩阵 $S = HPH^\top + R$ 做 `LDLT` 分解，
检查对角元 $D > 0$，再求解 $S X = H P$，取 $K = X^\top$，即
$K = P H^\top S^{-1}$。若 $S$ 非正定则跳过该次更新。

**误差状态更新：**

$$
\delta x_k = K_k \cdot r_k
$$

**名义状态更新（注入误差）：**

$$
T_{cw,\text{nom},k} \leftarrow T_{cw,\text{nom},k} \cdot \exp(\delta\xi_{cw,k}^\wedge)
$$
$$
T_{mc,\text{nom},k} \leftarrow T_{mc,\text{nom},k} \cdot \exp(\delta\xi_{mc,k}^\wedge)
$$

**协方差更新：**

$$
P_{k|k} = (I_{12} - K_k H_k) P_{k|k-1} (I_{12} - K_k H_k)^\top
          + K_k R_k K_k^\top
$$

采用 Joseph 形式，并在每次更新后对称化 $P \leftarrow \frac{1}{2}(P + P^\top)$，
同时用特征值检查 $P$ 的半正定性。

**误差状态重置：** 注入后误差状态归零，但误差坐标原点从
$T_{\text{nom}}$ 移到了 $T_{\text{new}} = T_{\text{nom}}\exp(\delta\hat\xi)$，
协方差必须同步变换：

$$
P \leftarrow G_{\text{reset}} P G_{\text{reset}}^\top, \qquad
G_{\text{reset}} = \begin{bmatrix}
J_r(\delta\hat\xi_{cw}) & 0 \\
0 & J_r(\delta\hat\xi_{mc})
\end{bmatrix}
$$

推导：$T_{\text{true}} = T_{\text{nom}}\exp(\delta\xi)
= T_{\text{new}}\exp(\delta\xi_{\text{new}})$，令
$\delta\xi = \delta\hat\xi + \epsilon$，则
$\delta\xi_{\text{new}} \approx J_r(\delta\hat\xi)\,\epsilon$。
Sophus 提供左雅可比，使用恒等式 $J_r(\xi) = J_l(-\xi)$ 计算。

**实用实现建议：** 观测雅可比 $H_k$ 可通过数值微分直接计算，避免解析推导 $\frac{\partial \theta}{\partial \delta\phi}$。对每个误差状态维度施加小扰动 $\epsilon$，计算 $h$ 的变化量，代码实现更简单且不易出错。图优化侧使用 Ceres AutoDiff，解析公式见 §3.2 与 `graph_slam.cpp`。

### 2.5 小地图延迟处理

小地图观测可能有显著延迟（网络/渲染流水线延迟）。方案：

在 EKF 中维护一个**状态队列**，当延迟的观测到达时，将观测与对应时刻的状态对齐做更新，然后重新传播到当前时刻。

延迟量 $\tau$ 已知（或在线估计），观测 $s_k$ 实际对应 $k-\tau$ 时刻：

$$
r_k = s_k - h(T_{cw,k-\tau}, T_{mc,k-\tau})
$$

**实现说明（`EKFSLAM`，已实现并通过 `delayed_ekf_test`）：**

- 通过 `init(T_cw, T_mc, P, timestamp)` 或 `setHistoryEnabled(true, timestamp)` 开启历史；
  每次 `predict(delta_T, Q, timestamp)` 保存该时刻的 `T_cw`、`T_mc`、`P`、帧间
  `delta_T`/`Q` 及参考角色位姿；
- `updateDelayed(obs, R, t_obs)` 与 `updateMinimapOdomDelayed(delta, R, t_obs)`
  在历史中查找与 `t_obs` 最近的状态（超过 `max_alignment_error_seconds` 拒绝；
  等距时优先较新的状态），先在该历史状态上执行更新，再依次用保存的 `delta_T`/`Q`
  和该时刻已有观测重传播到队尾，最后同步当前状态并重置里程计参考；
- 历史默认保留 600 条 / 30 s，可用 `setHistoryLimits()` 调整；超出范围的旧观测、
  未来时间戳和无历史情况均被拒绝并计入 `delayedStats()`；
- 未开启历史时旧 API（`init(T_cw, T_mc, P)`、`update()`、`updateMinimapOdom()`）
  不分配状态队列，行为不变。`slam_main` 已接入延迟观测缓冲：小地图里程计与
  SURF 观测带时间戳入队，按 `--minimap-delay` 到期后调用延迟 API，图优化写回
  前会先排空待处理观测；默认延迟为 `0`，等价即时更新。

---

## Phase 3: 图优化版本

### 3.1 因子图结构

**节点：**

| 节点 | 维度 | 数量 | 说明 |
|------|------|------|------|
| $T_{cw,i}$ | $SE(3)$ | $N$ | 每个关键帧的相机位姿 |
| $T_{mc}$ | $SE(3)$ | $1$ | 共享外参（全局唯一） |

**因子：**

| 因子 | 连接 | 残差维度 | 说明 |
|------|------|----------|------|
| VO 帧间约束 | $T_{cw,i} - T_{cw,i+1}$ | 6 | 相对位姿测量 |
| 小地图观测 | $T_{cw,i} - T_{mc}$ | 3 | 绝对位姿约束 |
| 小地图帧间里程计 | $T_{cw,i-1} - T_{cw,i}$（+ $T_{mc}$） | 3 | 角色世界系相对位移 |
| 先验因子 | $T_{cw,0}$ | 6 | 固定 Gauge 自由度 |

### 3.2 残差定义

#### VO 帧间约束

给定 VO 测量 $\Delta T_{i,i+1} \in SE(3)$，残差定义为相对位姿误差的切空间坐标：

$$
r_{vo}(T_{cw,i}, T_{cw,i+1}) = \log\left( T_{cw,i}^{-1} \cdot T_{cw,i+1} \cdot \Delta T_{i,i+1}^{-1} \right)^\vee \in \mathbb{R}^6
$$

其中 $\log(\cdot)^\vee: SE(3) \to \mathbb{R}^6$ 是李对数映射，
测量约定为 $T_{cw,i+1} = T_{cw,i} \cdot \Delta T_{i,i+1}$。
注意乘法顺序不可交换：误差必须写成
$\log(T_i^{-1} T_j \Delta T^{-1})$（右不变误差），不能写成
$\log(\Delta T^{-1} T_i^{-1} T_j)$。`GraphSLAM::evaluate()`、
`VOFactorFunctor` 和测试代码均使用前者。

**雅可比（右乘扰动）：**

令 $E = T_{cw,i}^{-1} T_{cw,i+1} \Delta T_{i,i+1}^{-1}$，
$\xi = \log(E)^\vee$，$r_{vo}=\xi$。

对 $T_{cw,i}$ 右乘扰动 $\delta\xi_i$：

$$
\frac{\partial r_{vo}}{\partial \delta\xi_i} = -\mathcal{J}_l^{-1}(\xi)
$$

对 $T_{cw,i+1}$ 右乘扰动 $\delta\xi_{i+1}$：

$$
\frac{\partial r_{vo}}{\partial \delta\xi_{i+1}} = \mathcal{J}_r^{-1}(\xi) \cdot \text{Ad}(\Delta T_{i,i+1})
$$

推导要点：$E' = \exp(-\delta\xi_i)\, E\, \exp(\text{Ad}(\Delta T)\,\delta\xi_{i+1})$，
再用 $\log(\exp(\delta)\,E) \approx \log(E)+\mathcal{J}_l^{-1}(\xi)\delta$ 和
$\log(E\exp(\delta)) \approx \log(E)+\mathcal{J}_r^{-1}(\xi)\delta$。
当残差收敛到零时 $E \to I$，$\mathcal{J}_r(I)=\mathcal{J}_l(I)=I_6$，雅可比简化为：

$$
\frac{\partial r_{vo}}{\partial \delta\xi_i} \approx -I_6, \quad
\frac{\partial r_{vo}}{\partial \delta\xi_{i+1}} \approx \text{Ad}(\Delta T_{i,i+1})
$$

实现见 `graph_slam.cpp` 的 `voFactorJacobians()`，使用 Sophus 的
`leftJacobianInverse()`，并利用 $\mathcal{J}_r(\xi)=\mathcal{J}_l(-\xi)$。

#### 小地图观测约束

给定小地图观测 $s_i = [x_w, z_w, \theta_w]^\top$，残差：

$$
r_{map}(T_{cw,i}, T_{mc}) = s_i - h(T_{cw,i} \cdot T_{mc}) \in \mathbb{R}^3
$$

**雅可比：**

与 EKF 中的观测雅可比相同：

$$
\frac{\partial r_{map}}{\partial \delta\xi_{cw,i}} = -\frac{\partial h}{\partial \delta\xi_{mw}} \cdot \text{Ad}(T_{mc}^{-1})
$$
$$
\frac{\partial r_{map}}{\partial \delta\xi_{mc}} = -\frac{\partial h}{\partial \delta\xi_{mw}}
$$

#### 先验约束

固定第一帧，消除 Gauge 自由度：

$$
r_{prior}(T) = \log\left( T_{\text{prior}}^{-1} \cdot T \right)^\vee \in \mathbb{R}^6
$$

其中 $T_{\text{prior}}$ 是初始化位姿 $T_{cw,0}^{\text{init}}$（外参节点也用同一先验因子）。
对 $T$ 右乘扰动的雅可比为
$\partial r_{prior}/\partial\delta\xi = \mathcal{J}_r^{-1}(\log(T_{\text{prior}}^{-1}T)^\vee)$。

#### 小地图帧间里程计约束（相对位移）

小地图除低频绝对观测外，还可对相邻帧做图像配准，得到角色在**世界系 XZ 平面**的帧间位移：

$$
\delta_{map,i} = \begin{bmatrix} x_i - x_{i-1} \\ z_i - z_{i-1} \\ \theta_i - \theta_{i-1} \end{bmatrix} \in \mathbb{R}^3
$$

其中 $(x_i,z_i,\theta_i) = h(T_{cw,i} \cdot T_{mc})$ 为第 $i$ 帧角色 2D 位姿。

残差（predicted minus measured，且 yaw 差分与残差都做角度归一化）：

$$
r_{odom}(T_{cw,i-1}, T_{cw,i}) =
\left[ h(T_{cw,i} \cdot T_{mc}) - h(T_{cw,i-1} \cdot T_{mc}) \right]
- \delta_{map,i} \in \mathbb{R}^3
$$

注意：该世界系差分一般**仍依赖** $T_{mc}$：
$\Delta t_w = (R_{cw,i}-R_{cw,i-1}) t_{mc} + (t_{cw,i}-t_{cw,i-1})$，
且 $\theta_w$ 来自 $T_{cw,i}T_{mc}$ 的前向轴。只有在 $t_{mc}=0$
或相邻帧旋转相同等退化情况下外参项才抵消。因此图优化因子显式连接
$T_{cw,i-1}$、$T_{cw,i}$ 与 $T_{mc}$，其雅可比为
$J_i = H_h(i)\text{Ad}(T_{mc}^{-1})$、
$J_{i-1} = -H_h(i-1)\text{Ad}(T_{mc}^{-1})$、
$J_{mc} = H_h(i)-H_h(i-1)$（$H_h$ 为上面的观测雅可比）。
EKF 中用同一预测模型并数值计算 12 维雅可比；图优化中用
`minimapOdomJacobians()` 与 AutoDiff，二者已相互校验。

### 3.3 优化问题

$$
\min_{T_{cw,0:N}, T_{mc}} \sum_{i=0}^{N-1} \| r_{vo,i} \|^2_{\Sigma_{vo}} + \sum_{i=0}^{N} \| r_{map,i} \|^2_{\Sigma_{map}} + \sum_{i=1}^{N} \| r_{odom,i} \|^2_{\Sigma_{odom}} + \| r_{prior} \|^2_{\Sigma_{prior}}
$$

使用 **Levenberg-Marquardt** 或 **Gauss-Newton** 迭代求解。

### 3.4 滑动窗口与边缘化

为限制计算量，`slam_main` 支持 `--graph-window <n>`（默认 `0` 不限制），
在每次图优化后保留最多 $n$ 个位姿节点（外参节点固定在索引 0）。

**Schur 补边缘化实现（`GraphSLAM::marginalize(idx)`）：**

设待边缘化节点为 $m$，其 incident factors 连接的剩余节点集合为 $r$。
在当前估计点用解析 Jacobian 线性化所有 incident factors：

$$
H = \begin{bmatrix} H_{mm} & H_{mr} \\ H_{rm} & H_{rr} \end{bmatrix},\qquad
b = \begin{bmatrix} b_m \\ b_r \end{bmatrix}
$$

其中 $H=\sum J_w^\top J_w$，$b=\sum J_w^\top r_w$。压缩掉 $m$ 后：

$$
H_s = H_{rr} - H_{rm} H_{mm}^{+} H_{mr},\qquad
b_s = b_r - H_{rm} H_{mm}^{+} b_m
$$

对 $H_s$ 做特征分解，构造白化矩阵 $W$ 使 $W^\top W = H_s$
（截断零/负特征值），并令目标扰动
$\delta^* = -H_s^{+} b_s$。删除节点 $m$ 及其 incident factors，
在剩余节点上注入 `MARGINAL_PRIOR` 因子：

$$
r_{\text{marg}} = W \left( v - \delta^* \right),\qquad
v_i = \log\left(T_{\text{ref},i}^{-1} T_i\right)^\vee
$$

其中 $T_{\text{ref},i}$ 是边缘化时刻剩余节点的参考位姿。
该因子通过 `DynamicAutoDiffCostFunction` 接入 Ceres（残差维数 $6|r|$）。
在已收敛图上单次边缘化后再优化，剩余节点最大位置变化 $<10^{-4}$ m；
连续边缘化到固定窗口后 `getChi2()` 与 Ceres cost 仍一致。

### 3.5 数值验证与可观测性

- 无噪声单因子测试：VO、MAP、MAP_ODOM、PRIOR 在真值处残差均 $<10^{-12}$，
  yaw 跨越 $\pm\pi$ 时残差正常归一化。
- 解析 Jacobian 与中心差分 Jacobian 对比：所有因子最大误差 $<10^{-5}$
  （实际为数值噪声量级）。
- Ceres mock：50 次迭代上限下 14 次 `CONVERGENCE`
  （function tolerance 触发），chi2 从 4026.67 降至 681.19。
- 无先验真值处 Gauss-Newton Hessian 的零空间维数为 7：
  包括全局 Y 平移、外参 Y 平移、外参绕局部 X/Z 的旋转，以及
  全局 yaw 与外参前向平移的耦合方向；条件数约 $4.6\times10^5$。
  加入先验后最小特征值由先验强度决定（约 $4.7\times10^{-2}$）。
- 延迟观测（§2.5）已实现：`delayed_ekf_test` 中延迟绝对观测/里程计重传播与同刻
  即时更新一致（位姿 log 误差、协方差最大差 `< 1e-8`），并验证了等距对齐、
  未来/过期拒绝与历史裁剪；`slam_main` 已通过 `--minimap-delay` 接入缓冲，
  并在图优化写回前先排空待处理观测。

---

## Phase 4: 小地图视频建图（SE(2)）

小地图视频建图把每帧清理后的图像中心视为角色位置，帧间配准得到二维相似变换
$A_k = \begin{bmatrix} sR(\Delta\theta) & \Delta t \\ 0 & 1 \end{bmatrix}$。
由于小地图图像位移与角色运动方向相反，关键帧相对位姿取逆变换

$$
T_{map,frame} = T_{map,frame-1} \cdot A_k^{-1}
$$

（实现中 `MinimapOdom` 输出 `ref_to_cur`，`MinimapMapper::inverseSimilarity()`
对其求逆并忽略尺度，得到 SE(2) 相对运动。）

位姿图节点为关键帧位姿 $T_i \in SE(2)$，连接 $i \to j$ 的测量 $M_{ij} \in SE(2)$
（里程计边或回环边）的残差定义为

$$
e_{ij} = \begin{bmatrix}
R(M_{ij})^\top \left(t_{rel} - t_{M_{ij}}\right) \\
\text{wrap}\left(\theta_{rel} - \theta_{M_{ij}}\right)
\end{bmatrix},
\quad
T_{rel} = T_i^{-1} T_j = (R_{rel}, t_{rel}, \theta_{rel})
$$

即先计算相对位姿 $T_i^{-1}T_j$，再用 $M_{ij}^{-1}$ 变换到测量局部系；角度差做
$\pm\pi$ 归一化（等价于 $M_{ij}^{-1}(T_i^{-1}T_j)$ 的平移与 $SO(2)$ 对数）。
Ceres 使用 `AutoDiffCostFunction` 与
`SPARSE_NORMAL_CHOLESKY` 求解（`pose_graph_2d.cpp`）。

`MinimapMapper` 的关键帧策略与约束：

- 首帧固定为单位参考节点，后续按平移/旋转/帧间隔阈值选择关键帧；
- 相邻关键帧之间加入 SE(2) 里程计边；
- 仅在当前关键帧附近搜索回环候选（最多 30 个），要求内点数、平移误差和旋转误差
  同时通过阈值才加入回环边并触发位姿图优化；
- 地图纹理通过关键帧位姿的仿射变换拼接，按关键帧置信度加权融合，输出
  `map_texture.png` 与 `map_texture_mask.png`；
- 低置信度/丢失帧标记 `valid=false`，连续丢失达到阈值时递增 `segment_id`
  以标记轨迹片段。

验证：81 帧合成闭环轨迹最大误差约 `0.42 px`，41 个关键帧、37 次回环，
拼接地图 `431x431`；`video_slam` 在 120 帧合成视频上生成 60 个关键帧、2 次回环
与 `802x802` 地图。

---

## 符号汇总

| 符号 | 说明 |
|------|------|
| $SE(3)$ | 特殊欧几里得群，刚体变换 |
| $\mathfrak{se}(3)$ | $SE(3)$ 的李代数 |
| $\xi^\wedge \in \mathfrak{se}(3)$ | $\mathbb{R}^6$ 到李代数的映射 |
| $\exp(\xi^\wedge) \in SE(3)$ | 李指数映射 |
| $\log(T)^\vee \in \mathbb{R}^6$ | 李对数映射 |
| $\text{Ad}(T) \in \mathbb{R}^{6\times6}$ | $SE(3)$ 伴随矩阵 |
| $T_{ab}$ | 从 $b$ 系到 $a$ 系的变换 |
| $\delta\xi$ | 右乘扰动（误差状态） |
