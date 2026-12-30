# Genshin SLAM Review Result

## 1. Review 范围

本次 review 对照 `docs/handoff.md` 和当前代码，检查了：

- 公式与坐标约定；
- EKF 数值稳定性；
- GraphSLAM 因子与 Jacobian；
- Schur 边缘化；
- 延迟观测与重传播；
- 小地图视频检测与建图；
- JSONL Socket Viewer；
- 构建和测试脚本。

## 2. 已完成并验证

### 2.1 公式统一

- VO 残差统一为 `log(T_i^-1 * T_j * Delta_T^-1)`；
- 测量约定统一为 `T_j = T_i * Delta_T`；
- yaw 统一为 `atan2(R(0,2), R(2,2))`；
- MAP、MAP_ODOM、PRIOR 和 VO 的文档、实现、测试定义一致。

### 2.2 EKF

- 使用 LDLT 求解 innovation covariance；
- 使用 Joseph 形式更新协方差；
- 更新后对协方差对称化；
- 误差注入后执行 covariance reset；
- 检查 innovation covariance 正定性；
- 支持带时间戳的状态历史和延迟观测重传播。

### 2.3 GraphSLAM

- VO/MAP/MAP_ODOM/PRIOR 解析 Jacobian 已实现；
- 解析 Jacobian 与数值 Jacobian 对比已通过；
- Ceres cost、gradient、step 和 termination diagnostics 已加入；
- Gauss-Newton Hessian 和可观测性分析已加入；
- Schur 补边缘化已注入 `MARGINAL_PRIOR`；
- `--graph-window` 滑动窗口已接入。

### 2.4 视频小地图与 Viewer

- 固定分辨率小地图检测和清理已实现；
- 小地图相似变换里程计已实现；
- 小地图关键帧、局部回环、SE(2) pose graph 和纹理拼接已实现；
- JSONL over TCP 协议已实现；
- Viewer 握手、FULL_STATE、增量消息、重连和序列缺口统计已实现。

## 3. 测试结果

`build.ps1` 和 `test.ps1` 执行成功。

### 后端

```text
VO/MAP/MAP_ODOM/PRIOR residual tests: PASS
Analytic Jacobian tests: PASS
Covariance reset test: PASS
Schur marginalization tests: PASS
Delayed EKF tests: PASS
```

### 小地图建图

```text
valid frames: 81/81
trajectory max error: 0.416924 px
closed-loop final error: 0.022021 px
keyframes: 41
loop closures: 37
mask coverage: 0.833173
```

### Socket Viewer

```text
JSON round-trip: PASS
Malformed envelope rejection: PASS
Bounded queue: PASS
HELLO/FULL_STATE handshake: PASS
Viewer reconnect: PASS
Sequence gap detection: PASS
```

## 4. 当前限制

### 4.1 可观测性

纯平面轨迹和 `[x,z,yaw]` 小地图观测无法完整观测外参。无先验 Hessian 存在 7 维零空间，外参 Y 平移、局部 roll/pitch 以及部分全局耦合方向需要先验或额外运动激励。

### 4.2 真实视频鲁棒性

当前视频链路已用合成视频和 smoke test 验证，但真实攻略视频仍需要验证：

- 分辨率和 UI 缩放变化；
- 视频压缩和运动模糊；
- 过场、剪辑和传送；
- 跟随视角小地图；
- 低纹理和重复纹理区域。

### 4.3 主流程集成

延迟观测 API 和重传播已经实现并通过测试，但 `slam_main` 仍主要使用即时更新，尚未接入完整的延迟观测缓冲。

### 4.4 Viewer 形态

`socket_viewer` 当前是控制台 + PNG 渲染，不是交互式 GUI；暂停、继续、请求 FULL_STATE 等按钮尚未实现。

## 5. 下一步建议

1. 执行一次 clean build，确认所有新增源文件完整重编译；
2. 建立纯生成双视角 Simulator；
3. 使用 Simulator 评估小地图和主视角融合；
4. 用真实攻略视频做端到端验证；
5. 将延迟观测缓冲接入 `slam_main`；
6. 再决定是否开发交互式 Viewer。
