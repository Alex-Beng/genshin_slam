# Simulator 接手设计

## 1. 目标

搭建一个完全程序生成的双视角模拟器，同时生成：

1. 小地图视角；
2. 3D 主相机视角。

两种视角必须由同一条真实角色轨迹和同一套相机-角色外参驱动，用于验证小地图解析、主视角 VO、EKF/GraphSLAM、Socket Viewer 以及最终轨迹误差。

## 2. 总体数据流

```text
Scenario / TrajectoryGenerator
          ↓
      SimPose[k]
       ↙     ↘
MinimapRenderer  Camera3DRenderer
       ↓              ↓
 Minimap frames    Scene frames
       └──────┬───────┘
              ↓
       UI / Noise Renderer
              ↓
  minimap.avi / scene.avi / composite.avi
              ↓
     SLAM modules and Viewer
```

核心真值关系：

```text
T_cw = T_mw * inverse(T_mc)
```

小地图和 3D 视角不得各自生成独立轨迹。

## 3. 模块划分

### 3.1 SimWorld

生成一个可控的人工世界：

- 地面和高低起伏；
- 网格道路、房间和岔路；
- 河流、山脊和障碍物；
- 重复纹理区域；
- 可回环区域；
- 具有语义 ID 的物体。

输出：

```text
world_map.png
walkable_mask.png
obstacle_mask.png
semantic_map.json
```

第一版不追求真实游戏画质，优先保证纹理角点、遮挡关系和几何可控。

### 3.2 TrajectoryGenerator

使用 SE(3) 或至少 SE(2)+高度生成轨迹：

- 直线；
- 圆周；
- 方形回环；
- 8 字回环；
- 停顿和转身；
- 跳跃/高度变化；
- 传送；
- 多片段轨迹。

每帧输出：

```cpp
struct SimPose {
    double timestamp;
    SE3 T_mw;
    SE3 T_cw;
    SE3 T_mc;
    Eigen::Vector3d velocity;
    Eigen::Vector3d angular_velocity;
    int segment_id;
};
```

### 3.3 MinimapRenderer

从世界地图生成俯视小地图。

#### 锁定方向模式

- 世界北向固定；
- 角色位于小地图中心；
- 地图背景随角色平移；
- 角色箭头显示 yaw。

#### 跟随视角模式

- 角色位于小地图中心；
- 地图背景随角色 yaw 旋转；
- 角色箭头可以固定或随视角变化。

输出：

```cpp
struct MinimapRender {
    cv::Mat raw;
    cv::Mat clean;
    cv::Mat dynamic_mask;
    Eigen::Vector2d player_uv;
    double player_yaw;
};
```

### 3.4 Camera3DRenderer

渲染主相机 3D 视角。给定世界点 (P_w)，使用：

```text
P_c = T_wc * P_w
p ~ K * P_c
T_wc = inverse(T_cw)
```

第一版可以采用简单 3D 软件渲染或轻量 OpenGL；后续再加入真实光照和复杂材质。

建议输出：

```text
scene RGB
depth
semantic mask
feature mask
```

深度和语义图主要用于评测，不默认提供给单目 VO，避免绕过单目问题。

### 3.5 UIRenderer

在小地图和主相机视角上叠加：

- 小地图边框；
- 角色箭头；
- 任务标记；
- 导航线；
- 队友标记；
- 传送黑屏；
- 交互提示；
- 任务文本。

UI 由带时间戳的事件驱动。

### 3.6 NoiseModel

提供可控干扰：

- 高斯像素噪声；
- 模糊；
- JPEG 压缩；
- 丢帧；
- 时间戳抖动；
- ROI 偏移；
- 小地图缩放跳变；
- 局部遮挡；
- 动态 UI 残留。

## 4. 文件输出

```text
sim_output/
  frames/
    scene_000001.png
    minimap_000001.png
    composite_000001.png
    depth_000001.exr
  video/
    scene.avi
    minimap.avi
    composite.avi
  truth/
    poses.jsonl
    trajectory.jsonl
    landmarks.jsonl
    events.jsonl
  map/
    world_map.png
    minimap_map.png
    semantic_map.png
  config.json
```

`composite.avi` 用于完整黑盒测试；`minimap.avi` 用于小地图链路；`scene.avi` 用于主视角 VO。

## 5. 真值格式

每帧至少保存：

```json
{
  "frame": 120,
  "timestamp": 4.0,
  "segment_id": 0,
  "T_mw": ["..."],
  "T_cw": ["..."],
  "T_mc": ["..."],
  "minimap": {
    "x": 10.2,
    "z": -3.4,
    "yaw": 1.57
  },
  "intrinsics": {
    "fx": 800,
    "fy": 800,
    "cx": 640,
    "cy": 360
  },
  "valid": true
}
```

真值用于计算：

- 角色轨迹误差；
- 相机 ATE；
- yaw 误差；
- VO scale drift；
- 外参误差；
- 小地图回环误差；
- 时间戳对齐误差。

## 6. 建议目录

```text
include/slam/sim/
  sim_pose.h
  sim_world.h
  sim_trajectory.h
  minimap_renderer.h
  camera_renderer.h
  ui_renderer.h
  sim_noise.h
  sim_ground_truth.h

src/sim/
  sim_world.cpp
  sim_trajectory.cpp
  minimap_renderer.cpp
  camera_renderer.cpp
  ui_renderer.cpp
  sim_noise.cpp
  sim_ground_truth.cpp

src/simulator_main.cpp
src/simulator_compare.cpp
scenarios/
  straight.json
  circle.json
  loop.json
  teleport.json
  follow_view.json
```

## 7. 测试场景

### Scene 1：直线

验证小地图平移、运动方向符号和单位换算。

### Scene 2：圆周

验证 yaw、旋转和平移耦合。

### Scene 3：方形回环

验证关键帧、回环检测、pose graph 和纹理拼接。

### Scene 4：重复纹理

验证错误匹配和错误回环拒绝。

### Scene 5：传送

验证 segment 切换、RESET 和位置跳变处理。

### Scene 6：UI 遮挡

验证动态元素清理和检测置信度。

### Scene 7：跟随视角

验证小地图旋转模式下的配准。

### Scene 8：延迟观测

验证时间戳延迟、EKF 历史对齐和重传播。

## 8. 实现阶段

### V1：双视角最小闭环

- 生成平面地图；
- 生成直线、圆和方形轨迹；
- 生成锁定方向小地图；
- 生成简单 3D 场景；
- 输出两路视频、合成视频和真值 JSONL。

### V2：接入现有模块

- 让 `video_slam` 读取模拟小地图视频；
- 让 `vo_test` 读取模拟 3D 视频；
- 增加自动误差比较器；
- 通过 Socket 发布真值和估计值。

### V3：困难场景

- 跟随视角；
- 低纹理和重复纹理；
- 遮挡、丢帧、模糊和压缩；
- 传送和多片段；
- 时间戳延迟。

### V4：真实 3D 渲染增强

- 地形网格；
- 深度和遮挡；
- 光照和材质；
- 动态物体；
- 可控 3D 特征点分布。

## 9. 第一版验收标准

无噪声条件下：

```text
小地图轨迹误差 < 1 px
回环误差 < 2 px
T_mw 与 T_cw*T_mc 一致
两个视频帧时间戳完全对应
```

加入中等噪声后：

```text
大多数帧有效
轨迹不发散
回环后误差显著下降
真实值与估计值可通过 Viewer 同时观察
```

## 10. 接手顺序

1. 先实现 `SimPose`、`SimWorld` 和轨迹生成器；
2. 再实现锁定方向小地图渲染；
3. 再实现简单 3D 相机渲染；
4. 输出 `minimap.avi`、`scene.avi` 和 `poses.jsonl`；
5. 接入现有 `video_slam` 与 `vo_test`；
6. 最后加入噪声、UI 事件、回环和 Socket Viewer 联调。

## 11. 实现状态与验收（2026-12-30）

### 11.1 已实现目标与文件

- CMake 目标：`sim_core`、`simulator_main`、`simulator_compare`、`simulator_test`（依赖 Eigen/OpenCV，无新增第三方库）。
- 核心模块：`include/slam/sim/` 与 `src/sim/`，覆盖程序化世界/语义图/障碍掩码、轨迹生成、锁定/跟随小地图渲染、3D 相机/深度/语义渲染、UI 事件、噪声模型、真值 JSONL 与场景 JSON 解析。
- 场景配置：`scenarios/*.json` 共 10 个，包含 `straight`、`circle`、`loop`、`figure8`、`teleport`、`follow_view`、`repeat_texture`、`low_texture`、`ui_occlusion`、`delayed_observation`；支持嵌套 `trajectory` / `camera` / `minimap` / `world` / `noise` 对象与自定义 `events`。
- 入口与比较器：`src/simulator_main.cpp` 生成双视角视频与真值；`src/simulator_compare.cpp` 输出小地图 RMSE/max/final、旋转误差、时间戳一致性与阈值退出码；`src/simulator_test.cpp` 覆盖核心、建图、VO、噪声/JSON 与场景文件。
- 双流 Viewer：`socket_viewer` 支持 `--truth-host` / `--truth-port` 同时连接真值流与估计流，`viewer_renderer` 支持估计轨迹与真值轨迹叠加；`video_slam` 新增 `--realtime` / `--replay` 按媒体时间戳播放。

### 11.2 关键修正

- `MinimapMapper::playerCenterInCrop()` 使用检测圆心相对裁剪 ROI 的位置，避免检测 ROI 抖动被误判为角色位移。
- `MinimapRenderer` 增加缓存低分辨率预滤波纹理，避免高分辨率世界图直接降采样导致的锯齿/摩尔纹和边缘漂移。
- `MinimapDetector` 圆心评分偏好向内径向边缘并检查内外对比度，避免把外环外缘误判为小地图边缘导致半径/圆心跳动。
- `MinimapMapperConfig::keyframe_max_frame_gap` 调整为 15，提高 15/30 fps 下回环约束密度。
- `simulator_compare` 旋转误差改用 `atan2(skew_norm/2, cos)`，避免 `acos` 精度损失。

### 11.3 实测验收

- `simulator_test`：全部通过。straight 内存建图 RMSE `0.5087 px`、max `0.9872 px`；loop 内存建图 `201/201` 有效，RMSE `0.4089 px`、final `0.2569 px`、10 次回环；3D 相机 VO 跟踪 `25/26` 帧、平均内点 `373`；场景 JSON 解析全部通过。
- 干净直线端到端（`scenarios/straight.json`，61 帧）：`61/61` 有效；真值契约平移误差 `0.0000 m`、旋转误差 `0.0000 deg`；小地图 raw RMSE `0.4938 px`、max `0.9850 px`、final `0.5007 px`；similarity aligned RMSE `0.2370 px`。
- 嵌套场景文件端到端（`scenarios/loop.json`，201 帧）：`201/201` 有效、14 个关键帧、10 次回环；真值契约误差 `0.0000 m` / `0.0000 deg`；raw RMSE `0.7503 px`、max `1.6469 px`、final `0.4815 px`；similarity aligned RMSE `0.3253 px`、final `0.2667 px`。
- 中等噪声回环（noise seed 42，201 帧）：`201/201` 有效，raw RMSE `3.43 px`、final `0.688 px`，similarity aligned RMSE `1.78 px`，未发散。
- UI 遮挡场景（`scenarios/ui_occlusion.json`，5 帧、`--no-videos --save-frames`）：生成 `frames/*.png` 与 `truth/events.jsonl`，10 个自定义事件完整保留（任务文本 1、导航标记 1、队友标记 2、交互提示 2、小地图遮挡 4）。
- 双流 Viewer 联调：真值流与 `video_slam` 估计流同时连接成功，两路各收到 45 个轨迹点并渲染双轨迹 PNG。

### 11.4 注意事项

- 完整回归使用 `.\scripts\test.ps1`；`simulator_test.exe` 需从仓库根目录运行（读取 `scenarios/`）。
- 默认视频编码为有损 `mjpg`；精确误差对比建议 `--video-codec ffv1`，但 201 帧约 117 MB/文件。
- 双流 Layer 坐标统一使用 `local_minimap`：`simulator_main --publish-frame local_minimap` 与 `video_slam` 均以首帧角色为原点、像素为单位。
- 当前 Simulator 为程序化 2.5D 渲染；小地图检测器面向固定参考几何，跟随视角/低纹理等场景仍受现有 `MinimapOdom` 局限影响。

### 11.5 Review 修复补充（2026-12-30）

- 噪声与帧合成：scene 与 minimap 各自施加一次噪声/模糊，composite 从带噪声的 minimap 复制并绘制 UI，三种输出各自只做一次 JPEG 压缩；`--noise-seed` 同时影响亮度与色度噪声，`minimap.avi` 也实际包含噪声。
- 真值时间：`timestamp_jitter_ms` 通过 `observed_timestamp` 写入 `poses.jsonl`，真值发布器和 `simulator_compare` 均使用该时间戳做对齐检查。
- 场景与 CLI：内置默认场景优先加载 `scenarios/<name>.json`，找不到时回退且默认值与 JSON 对齐；`validateScenario()` 校验解析结果与 CLI 覆盖值，非法 CLI 返回码 2，非法 JSON/越界字段拒绝加载。
- 发布语义：新增 `--publish-linger-ms`（默认 300ms，范围 `0..600000`）；`ResultPublisher::stop()` 在 `stop_drain_timeout_ms` 内排空队列和客户端发送缓冲。`local_minimap` 发布时 `locked` 模式使用世界 yaw，`follow` 模式使用相对首帧 yaw。
- Viewer：两路 `coordinate_frame` 不一致时隐藏真值轨迹/位姿，并在状态面板显示 `WARNING: frame mismatch; truth overlay hidden`。
- 回归覆盖：`scripts/test.ps1` 增加非法 CLI 校验、`vo_test` + `simulator_compare --vo`、loop 201 帧、medium noise、`follow_view`/`teleport` 元数据和双流 Viewer 冒烟；`viewer_smoke.ps1 -Dual` 先生成媒体、再按 Viewer -> truth/estimate 发布器顺序启动并使用 linger。
- 仍保留的限制：场景 `minimap_delay` 目前仅作为配置/真值元数据，不会实际延迟视频或发布流；验证延迟观测请使用 `slam_main --minimap-delay`。真实视频低纹理鲁棒性、程序化 3D 渲染质量与纯平面外参可观测性未在本次 review 修复中扩大处理范围。
