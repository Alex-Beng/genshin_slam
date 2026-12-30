# Genshin SLAM Review Report

## 1. 审查结论

当前版本已经基本达到最新 `AGENTS.md` 描述的状态：后端数学修复、延迟观测、小地图视频建图、程序化双视角 Simulator、Socket Viewer 和主流程 smoke test 均已接通。

本次未发现阻断性错误。主要剩余问题集中在 clean build、真实视频低纹理鲁棒性、简化 3D 渲染与工程提交整理。

## 2. 审查范围

本次对照项目文档和当前源码检查了：

- EKF、GraphSLAM、Jacobian、Hessian 和 Schur 边缘化；
- 延迟观测 API 与 `slam_main` 主流程接入；
- 小地图检测、清理、里程计和视频建图；
- 程序化双视角 Simulator；
- JSONL Socket Publisher/Viewer；
- 原生 Win32 Viewer 窗口；
- 场景文件、误差比较器和测试脚本；
- README、AGENTS.md 与代码接口的一致性。

## 3. 已完成并验证的功能

### 3.1 后端数学和数值稳定性

- VO 残差统一为 `log(T_i^-1 * T_j * Delta_T^-1)`；
- yaw 统一为 `atan2(R(0,2), R(2,2))`；
- EKF 使用 LDLT 求解 innovation covariance；
- EKF 使用 Joseph 协方差更新；
- EKF 更新后进行协方差对称化和 covariance reset；
- VO/MAP/MAP_ODOM/PRIOR 解析 Jacobian 已实现；
- 解析 Jacobian 与数值 Jacobian 对比通过；
- Ceres 迭代 cost、gradient、step 和 termination diagnostics 已实现；
- Gauss-Newton Hessian 和零空间分析已实现；
- Schur 补边缘化已生成并注入 `MARGINAL_PRIOR`；
- `--graph-window` 滑动窗口已接入。

### 3.2 延迟观测

- EKF 状态历史已实现；
- 延迟绝对小地图观测已实现；
- 延迟小地图 odometry 已实现；
- 观测时间戳对齐、历史裁剪和越界拒绝已实现；
- 延迟更新后的历史重传播已实现；
- `slam_main --minimap-delay` 已将小地图观测放入待处理队列；
- 图优化写回前和主循环结束时会排空待处理观测。

### 3.3 小地图视频建图

- 小地图圆形 ROI 检测；
- 动态 UI、边框和角色区域清理；
- ORB/BF ratio + RANSAC 相似变换；
- 关键帧选择；
- 局部回环检测；
- SE(2) pose graph 优化；
- 置信度加权纹理拼接；
- 轨迹片段标记和 JSONL 输出。

### 3.4 Simulator

- 程序化世界和语义图；
- 直线、圆周、方形回环、8 字、跳跃、传送等轨迹；
- 锁定方向和跟随视角小地图；
- 程序化 3D 相机视角；
- depth 和 semantic 输出；
- UI 事件和噪声模型；
- 场景 JSON 解析；
- 双视角视频和真值 JSONL；
- 真值与估计轨迹比较器；
- 真值流和估计流双流 Viewer。

### 3.5 Socket Viewer

- JSONL over TCP 协议；
- HELLO/FULL_STATE 握手；
- POSE、TRAJECTORY_APPEND、DIAGNOSTICS、RESET；
- 有界队列和 latest snapshot；
- 自动重连；
- PING/PONG RTT；
- sequence gap 统计；
- PNG XZ 轨迹渲染；
- Windows 原生 GDI 窗口；
- 真值和估计轨迹双流叠加；
- `p`/空格暂停、`r` 请求状态、`c` 清空轨迹、`q` 退出。

## 4. 测试证据

本次运行：

```powershell
.\scripts\build.ps1
.\scripts\test.ps1 -NoWindow
```

所有测试通过。

### 4.1 后端和延迟观测

```text
EKF covariance checks: PASS
Analytic Jacobian tests: PASS
Schur marginalization: PASS
Delayed EKF: PASS
```

主流程延迟 smoke：

```text
SURF localizations: 2
minimap odometry: 14
Delayed EKF applied: 16
replayed steps: 74
rejected_out_of_range: 0
rejected_future: 0
pending: 0
```

### 4.2 小地图建图

```text
valid frames: 81/81
trajectory RMSE: 0.231925 px
closed-loop final error: 0.012311 px
keyframes: 41
loop closures: 37
mask coverage: 0.830653
```

### 4.3 Socket Viewer

```text
JSON round-trip: PASS
Malformed envelope rejection: PASS
Bounded queue: PASS
HELLO/FULL_STATE: PASS
Viewer reconnect: PASS
Sequence gap detection: PASS
PNG renderer: PASS
Viewer smoke: PASS
```

### 4.4 Simulator

```text
T_mw == T_cw * T_mc: PASS
trajectory scenarios: PASS
teleport segment switch: PASS
jump height profile: PASS
minimap detection: PASS
follow-view minimap: PASS
straight mapping RMSE: 0.508695 px
loop mapping RMSE: 0.408915 px
loop final error: 0.256864 px
3D VO tracking: 25/26 frames
mean VO inliers: 373
scenario JSON parsing: PASS
```

Simulator end-to-end smoke：

```text
generated scene.avi
generated minimap.avi
generated composite.avi
generated poses.jsonl
video_slam valid frames: 40/40
minimap raw RMSE: 0.3237 px
similarity aligned RMSE: 0.2632 px
max timestamp diff: 0.0000 s
```

## 5. 风险和剩余限制

### P1：尚未执行 clean build

本次构建输出为：

```text
ninja: no work to do.
```

因此本次证明的是现有构建产物通过测试，尚不能完全证明所有源码从零编译。正式交付前应执行：

```powershell
Remove-Item -Recurse -Force .\build
.\scripts\build.ps1
.\scripts\test.ps1 -NoWindow
```

### P1：真实视频低纹理鲁棒性不足

当前文档记录的真实视频结果：

```text
genshin_bilibili_run.mp4: 300/300 有效
genshin_explore_30s.mp4: 29/300 有效
```

说明低纹理、偏暗小地图仍会导致检测失败。后续需要增加亮度归一化、多尺度候选检测、历史 ROI 预测和训练模型 fallback。

### P1：Simulator 不是完整游戏级 3D 渲染

当前 Simulator 是程序化 2.5D/简化 3D 渲染，能够验证位姿关系、遮挡基础、VO 特征和数据接口，但不代表真实游戏中的：

- 复杂光照；
- 材质和后处理；
- 复杂地形；
- 动态 NPC；
- 真实遮挡分布。

### P2：小地图跟随视角模式

低纹理或大角度旋转时，MinimapOdom 的 yaw 仍可能失败。当前最可靠的模式是锁定方向。

### P2：图优化可观测性

纯平面轨迹下，外参 Y 平移和局部 roll/pitch 仍不可观测；这是观测模型限制，需要先验或额外运动激励。

### P2：滑动窗口线性化误差

连续边缘化会累积线性化误差，窗口大小和重线性化策略仍需按真实运行负载调节。

### P2：工程状态尚未整理

当前有大量未提交改动，且 `.myflicker/` 仍是未跟踪目录。提交前应确认：

- `.myflicker/` 是否加入 `.gitignore`；
- `build/`、测试视频和输出目录是否被忽略；
- `include/slam/sim/`、`src/sim/`、`viewer/`、`scenarios/` 是否全部纳入提交；
- README、AGENTS.md 和 docs 是否与最终接口一致。

## 6. 总体评级

| 模块 | 状态 | 结论 |
|---|---|---|
| EKF/GraphSLAM 数学 | 完成 | 测试通过 |
| 延迟观测 | 完成 | 已接入 `slam_main` |
| 小地图解析 | 完成基础版 | 低纹理仍需优化 |
| 小地图建图 | 完成基础版 | 合成数据精度良好 |
| Simulator | 完成 V1/V2 | 程序化 3D，不等同真实游戏 |
| Socket Viewer | 完成 | 协议、窗口和双流已验证 |
| 真实视频 | 部分完成 | 场景差异较大 |
| Clean build | 待做 | 正式交付前必须执行 |
| 工程提交整理 | 待做 | 需清理未跟踪文件 |

## 7. 建议下一步

1. 执行 clean build 和全量测试；
2. 检查 `.gitignore` 和未跟踪文件；
3. 固化 Simulator 输出格式和场景文件；
4. 优化低纹理真实视频的小地图检测；
5. 运行真实视频 Viewer 端到端测试；
6. 根据需要增强 Simulator 的 3D 光照、材质和遮挡；
7. 最后再进行提交或生成新的 handoff。
