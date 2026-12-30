# Genshin SLAM Handoff 2

## 1. 当前结论

上一版 handoff 中关于公式一致性、EKF 数值稳定性、因子 Jacobian、Ceres 诊断和 Schur 边缘化的问题，当前已经完成实现并通过测试。

项目现在可以进入下一阶段：真实视频链路、小地图自动解析、Socket Viewer 和延迟观测。

## 2. 已完成内容

### 2.1 公式和坐标约定

- VO 残差统一为：

  ```text
  r_vo = log(T_i^-1 * T_j * Delta_T^-1)
  ```

- 测量约定统一为：

  ```text
  T_j = T_i * Delta_T
  ```

- 小地图 yaw 统一为：

  ```text
  yaw = atan2(R(0,2), R(2,2))
  ```

- MAP、MAP_ODOM、PRIOR 和 VO 的 `evaluate()`、Ceres functor、文档和测试已统一。

### 2.2 EKF

- 使用 LDLT 求解 innovation covariance，不再显式求逆；
- 使用 Joseph 形式更新协方差；
- 更新后对协方差做对称化；
- 增加误差注入后的 covariance reset；
- 检查 innovation covariance 正定性；
- 保持右乘 SE(3) 误差状态约定。

### 2.3 GraphSLAM

- 增加 VO/MAP/MAP_ODOM/PRIOR 的解析 Jacobian；
- 增加无噪声残差测试；
- 增加解析 Jacobian 与数值 Jacobian 对比；
- 增加 Ceres 迭代 cost、gradient、step 和终止原因日志；
- 增加 `lastSolveSummary()`；
- 增加 Gauss-Newton Hessian 计算和可观测性分析；
- `marginalize()` 已通过 Schur 补生成 `MARGINAL_PRIOR`；
- `--graph-window <n>` 已支持滑动窗口；
- 支持反复边缘化并验证窗口规模。

## 3. 最新验证结果

运行命令：

```powershell
.\scripts\build.ps1
.\scripts\test.ps1
```

### EKF

```text
Covariance symmetry err: 4.337e-19
Covariance min eigenvalue: 1.861e-05
```

协方差对称性和半正定性检查通过。

### 因子与 Jacobian

```text
VO raw residual at truth: PASS
MAP graph chi2 at truth: PASS
MAP_ODOM graph chi2 at truth: PASS
PRIOR graph chi2 at truth: PASS
VO Jacobian: PASS
MAP observation Jacobian: PASS
MAP Jacobian: PASS
MAP_ODOM Jacobian: PASS
PRIOR Jacobian: PASS
EKF covariance reset Jacobian: PASS
```

### 图优化

```text
Initial chi2: 4026.67
Final chi2:   681.194
Termination:  CONVERGENCE
Iterations:   14
```

### Schur 边缘化

```text
marginalize removes oldest node: PASS
marginalize injects Schur prior: PASS
noiseless Schur prior is zero at ground truth: PASS
marginalized graph optimize keeps truth: PASS
repeatedly marginalized graph: PASS
windowed chi2 matches Ceres cost: PASS
```

## 4. 当前可观测性结论

在纯平面轨迹和小地图 `[x,z,yaw]` 观测下，外参不能完全观测。

无先验 Hessian 当前检测到 7 维零空间，主要包括：

- 全局 Y 平移；
- 外参 Y 平移；
- 外参局部 roll/pitch 方向；
- 全局 yaw 与外参前向平移的耦合方向。

因此当前 mock 中外参仍可能有明显误差：

```text
Extrinsic translation err: 0.0816 m
Extrinsic rotation err:    3.9582 deg
```

这属于观测模型和运动轨迹的可观测性限制，不应简单判断为 Ceres 未收敛。

## 5. 尚未完成的问题

### 5.1 延迟观测

`docs/derivation.md` 中的 EKF 状态队列和延迟观测重传播尚未接入主流程。

需要增加：

- 带时间戳的状态历史；
- 观测对应时间查找；
- 历史状态更新；
- 从观测时刻重传播到当前时刻；
- 丢帧和超出缓存范围处理。

### 5.2 真实视频链路

当前验证主要使用 mock 数据，尚未完成：

- 视频帧时间戳管理；
- 自动检测小地图 ROI；
- 动态 UI 遮罩；
- 角色箭头检测；
- 小地图在线拼接建图；
- 视频剪辑和过场片段管理。

### 5.3 Socket Viewer

架构已经写入 `docs/feature.md`，但代码尚未实现。

计划新增：

```text
include/slam/result_protocol.h
include/slam/result_publisher.h
include/slam/result_snapshot.h
src/result_protocol.cpp
src/result_publisher.cpp
viewer/viewer_client.cpp
viewer/viewer_renderer.cpp
```

第一版建议使用 JSON Lines over TCP，确认数据字段和交互流程后，再切换到带版本号的二进制协议。

## 6. 下一阶段优先级

### P0：真实视频小地图解析

1. 增加视频帧和时间戳接口；
2. 固定分辨率下启发式检测小地图；
3. 增加动态元素遮罩；
4. 输出小地图帧质量和检测置信度；
5. 使用现有 `MinimapOdom` 做连续帧运动估计。

### P1：Socket 结果发布

1. 定义 `PoseMessage`、`TrajectoryPointMessage` 和 `DiagnosticsMessage`；
2. 实现非阻塞 `ResultPublisher`；
3. 实现 TCP 客户端和重连；
4. 支持 `HELLO`、`FULL_STATE`、`POSE`、`TRAJECTORY_APPEND`；
5. 实现最小 Viewer，显示 XZ 轨迹和当前位姿。

### P1：小地图视频建图

1. 关键帧选择；
2. SE(2) 小地图配准；
3. 地图纹理拼接；
4. 回环检测；
5. 2D pose graph 优化。

### P2：延迟观测

在视频时间戳和小地图观测可靠后，再接入 EKF 状态队列和重传播，避免先在无时间基准的输入上实现复杂逻辑。

## 7. 重要运行约束

- 小地图当前最可靠的模式是“锁定方向”；
- “跟随视角”模式下 yaw 相位相关估计仍不可靠；
- `SurfLocator` 仍是可选的预计算地图对齐模块；
- `output.png` 不随仓库提供；
- BitBlt 不能保证独占全屏、最小化或被遮挡窗口的捕获；
- `marginalize()` 反复执行会累积线性化误差，需要监控窗口大小和重线性化策略；
- 当前没有 CI 和独立测试框架，验证依赖本地脚本和 mock 测试。

## 8. 交接入口

- 总体功能架构：[docs/feature.md](feature.md)
- 公式推导：[docs/derivation.md](derivation.md)
- 历史问题清单：[docs/handoff.md](handoff.md)
- 构建脚本：[scripts/build.ps1](../scripts/build.ps1)
- 测试脚本：[scripts/test.ps1](../scripts/test.ps1)
