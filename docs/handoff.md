# Genshin SLAM Handoff

## 当前状态

- 构建正常，MSYS2 UCRT64 + C++17 配置可用。
- EKF mock 可运行，但长期漂移明显。
- GraphSLAM mock 可运行，但 50 次迭代后仍未充分收敛。
- 当前主要问题集中在公式一致性、误差状态注入和可观测性验证。

## 已确认问题

### P0：VO 残差公式需要统一

代码实际使用：

\[
r_{vo}=\log(T_i^{-1}T_j\Delta T^{-1})
\]

需要确保以下位置完全一致：

- `docs/derivation.md`
- `GraphSLAM::evaluate()`
- `VOFactorFunctor`
- 图优化测试中的残差定义

SE(3) 中乘法顺序不可交换，不能混用：

\[
\log(\Delta T^{-1}T_i^{-1}T_j)
\]

和：

\[
\log(T_i^{-1}T_j\Delta T^{-1})
\]

### P0：统一 yaw 定义

当前实现应统一为：

\[
yaw=\operatorname{atan2}(R_{02},R_{22})
\]

文档中仍有 `atan2(R21,R11)`、`atan2(R10,R00)` 等旧定义，需要清理。

### P1：EKF 缺少 covariance reset

误差注入后：

```cpp
T = T * SE3::exp(delta_xi);
```

应同步变换误差协方差：

\[
P \leftarrow G_{\text{reset}}PG_{\text{reset}}^T
\]

否则大更新时误差坐标和协方差不一致，可能造成增益错误和收敛变差。

### P1：EKF 数值稳定性不足

当前使用：

```cpp
S.inverse()
```

建议改为 `LDLT.solve()`，并在每次更新后执行：

```cpp
P = 0.5 * (P + P.transpose());
```

同时检查 `S` 和 `P` 的正定性。

### P1：图优化收敛不充分

当前测试结果：

```text
Initial chi2: 15765.8
Final chi2:   13463.6
Camera ATE:   0.1342 m
Extrinsic R error: 3.9582 deg
```

说明残差虽然下降，但仍有明显误差。需要输出 Ceres termination reason、每次迭代 cost、gradient norm 和 step norm。

## 已知可观测性问题

- 纯平面轨迹下，外参 Y 平移不可观测。
- 小地图观测只提供 XZ 和 yaw，无法完整约束 SE(3) 外参。
- 需要依赖外参先验或引入具有高度/俯仰变化的轨迹。
- `marginalize()` 当前只是删除节点，没有注入 Schur 补先验。

## 验证结果

### EKF mock

```text
Camera ATE:       0.2350 m
Character ATE:    0.2468 m
Extrinsic t err:  0.0651 m
Extrinsic R err:  1.0703 deg
```

误差随时间漂移，frame 120 处相机误差约 0.34 m。

### GraphSLAM mock

```text
Camera ATE:       0.1342 m
Character ATE:    0.1178 m
Extrinsic t err:  0.0816 m
Extrinsic R err:  3.9582 deg
```

图优化优于 EKF，但外参旋转仍未稳定收敛。

## 推荐后续顺序

1. 修正文档中的 VO 残差顺序和 yaw 公式。
2. 为 EKF 增加 covariance reset。
3. 将 EKF 的 `S.inverse()` 改为 LDLT 求解。
4. 增加无噪声单因子测试：VO、MAP、MAP_ODOM 在真值处残差均应接近 0。
5. 对所有因子做解析 Jacobian/数值 Jacobian 对比。
6. 增加 Hessian 奇异值和条件数输出，验证外参不可观测方向。
7. 增加 Ceres 迭代日志，确认实际停止原因。
8. 最后再处理滑动窗口边缘化和延迟观测。
