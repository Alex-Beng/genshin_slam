# 视频攻略轨迹重建与导航功能架构

## 1. 目标

从攻略视频中自动提取小地图、主视角和 UI 信息，重建角色运动轨迹与局部地图，并为后续的轨迹跟随、路线复现、目标导航和偏离检测提供统一数据基础。

系统不依赖预计算的大地图特征。预计算地图或 `SurfLocator` 可以作为可选的全局对齐模块，但不是视频建图的前置条件。

## 2. 总体架构

```text
视频输入
  ↓
VideoDecoder / Timestamp
  ↓
VideoParsingLayer
  ├─ MinimapDetector
  ├─ MinimapCleaner
  ├─ PlayerMarkerDetector
  ├─ UIDetector / OCR
  └─ MainViewExtractor
  ↓
ObservationLayer
  ├─ MinimapObservation
  ├─ UIEventObservation
  └─ VisualOdometryObservation
  ↓
Mapping & Estimation
  ├─ MinimapOdom
  ├─ MinimapMapper
  ├─ SE2 Pose Graph
  ├─ Camera VO / VIO
  └─ Fusion / Calibration
  ↓
Trajectory & Semantic Layer
  ├─ GlobalTrajectory
  ├─ EventTimeline
  ├─ Walkable / Obstacle Map
  └─ Route Database
  ↓
应用层
  ├─ 轨迹回放
  ├─ 轨迹跟随
  ├─ 目标导航
  └─ 偏离路线检测
```

## 2.1 Socket 结果显示

参考 OpenVSLAM 的结果显示方式，增加独立的 Socket 可视化端。SLAM 主进程负责实时估计和发布结果，Viewer 进程负责接收、缓存和显示，二者不共享内部状态，也不把 GUI 逻辑放入估计线程。

```text
SLAM Process
  ├─ EKF / GraphSLAM
  ├─ MinimapMapper
  ├─ Trajectory / EventTimeline
  └─ ResultPublisher ── TCP/UDP ──> Viewer Process
                                      ├─ 3D/2D trajectory
                                      ├─ minimap / reconstructed map
                                      ├─ camera and character pose
                                      ├─ keyframes / landmarks
                                      └─ diagnostics
```

### 传输方式

第一版建议使用 TCP：

- 可靠传输关键帧、地图和诊断数据；
- 连接断开后可以重新连接；
- Viewer 启动晚于 SLAM 时，可以请求当前完整状态；
- 小地图图像和大块地图可以单独使用压缩消息。

实时高频位姿可以在后续增加 UDP 或独立的 latest-state 通道，但不能让丢包阻塞 SLAM 主线程。

### 消息协议

所有消息使用固定头部加 Payload：

```text
Header {
    uint32 magic;
    uint16 version;
    uint16 message_type;
    uint32 payload_size;
    uint64 sequence;
    double timestamp;
}
Payload
```

建议的消息类型：

```text
HELLO              Viewer/SLAM 能力协商
FULL_STATE         当前完整状态快照
POSE               相机/角色实时位姿
TRAJECTORY_APPEND  新增轨迹点
KEYFRAME           关键帧和位姿
MINIMAP_FRAME      当前小地图图像
MAP_TILE           地图瓦片或拼接地图更新
UI_EVENT           UI/任务/传送事件
DIAGNOSTICS        残差、协方差、Hessian 和跟踪状态
RESET              坐标系或地图重置
PING/PONG          心跳和延迟检测
```

### 结果数据接口

建议不要直接序列化 Sophus 或 Eigen 对象，而使用稳定的协议结构：

```cpp
struct PoseMessage {
    double timestamp;
    uint64_t sequence;
    double position[3];
    double quaternion[4]; // qw, qx, qy, qz
    double velocity[3];
    uint32_t frame_id;
    uint8_t pose_type;    // camera / character / map
};

struct TrajectoryPointMessage {
    double timestamp;
    double x;
    double y;
    double z;
    double yaw;
    float confidence;
    uint32_t segment_id;
};
```

### Viewer 功能

第一版 Viewer 应支持：

- 实时显示相机和角色当前位置；
- 绘制 XZ 平面轨迹；
- 显示当前小地图和重建地图；
- 显示关键帧位置及时间戳；
- 显示 VO、EKF、GraphSLAM 的状态；
- 显示跟踪失败、回环、传送和任务事件；
- 显示当前残差、协方差对角线和优化状态；
- 暂停、继续、清空轨迹和请求全量状态。

### 实时线程约束

`ResultPublisher` 必须是非阻塞的：

- 估计线程只写入有界 ring buffer 或 latest-state cache；
- 网络线程负责序列化和发送；
- Viewer 断开时丢弃非关键的高频帧，不影响 SLAM；
- 完整地图和关键帧使用低频可靠消息；
- 队列溢出时保留最新位姿和最新诊断数据。

### 坐标系与重连

Viewer 必须明确显示当前坐标系版本。执行以下操作时发送 `RESET`：

- 视频片段切换；
- 地图重新初始化；
- 全局坐标对齐；
- GraphSLAM 写回 EKF；
- 轨迹片段开始新的局部坐标系。

Viewer 重连后先发送：

```text
HELLO -> FULL_STATE -> TRAJECTORY_APPEND / POSE stream
```

这样可以避免 Viewer 只收到增量消息而缺失地图和历史轨迹。

### 目录建议

```text
include/slam/
  result_protocol.h
  result_publisher.h
  result_snapshot.h

src/
  result_protocol.cpp
  result_publisher.cpp

viewer/
  viewer_server.cpp
  viewer_client.cpp
  viewer_renderer.cpp
```

第一阶段可以先实现 JSON Lines over TCP，便于调试；协议稳定后再切换到二进制 Payload。无论采用哪种编码，消息头中的版本号和序列号必须保留。

## 3. 视频解析层

### 3.1 VideoDecoder

负责读取视频帧和时间戳，不依赖固定帧率假设。

输出：

```cpp
struct VideoFrame {
    double timestamp;
    cv::Mat image;
    int frame_index;
};
```

需要支持：

- 可变帧率；
- 视频跳转；
- 关键帧抽取；
- 视频片段边界检测；
- 无效帧和过场帧标记。

### 3.2 MinimapDetector

从整帧中检测小地图区域。

第一版采用启发式方法：

- 分辨率和位置先验；
- 圆形边缘检测；
- 透明边框检测；
- 连续帧稳定性验证。

后续增加轻量检测/分割模型作为候选框生成器，几何拟合负责精确确定圆心和半径。

输出：

```cpp
struct MinimapRegion {
    cv::Rect roi;
    cv::Point2f center;
    float radius;
    float confidence;
    bool valid;
};
```

### 3.3 MinimapCleaner

清理不应参与地图配准的动态元素：

- 角色箭头；
- 任务标记；
- 队友标记；
- 导航线；
- 小地图边框；
- 动态动画效果。

输出原始小地图和清理后图像两种版本。原始图像用于可视化，清理图像用于匹配和拼接。

### 3.4 PlayerMarkerDetector

检测角色在小地图中的位置和方向。

可采用：

- 颜色与形状规则；
- 模板匹配；
- 小型目标检测模型；
- 多帧跟踪与 Kalman filter。

输出：

```cpp
struct PlayerMarkerObservation {
    Eigen::Vector2d uv;
    double yaw;
    double confidence;
    bool valid;
};
```

## 4. UI 事件层

UI 不直接作为字符串使用，而是转换成统一事件：

```cpp
enum class UiEventType {
    TeleportStart,
    TeleportEnd,
    QuestPrompt,
    InteractionPrompt,
    CombatStart,
    CombatEnd,
    Climb,
    Glide,
    Swim,
    Cutscene,
    Unknown
};

struct UiEvent {
    double timestamp;
    UiEventType type;
    std::string text;
    double confidence;
};
```

固定 UI 使用区域模板和颜色规则；动态 UI 使用 OCR、图标分类和时序状态机。

事件检测结果可以用于：

- 切分连续轨迹片段；
- 标记传送点；
- 判断运动状态；
- 解释轨迹中的速度或位置突变；
- 为任务路线建立语义节点。

## 5. 统一观测接口

视频解析层向后端只输出观测，不暴露检测模型细节：

```cpp
struct VideoObservation {
    double timestamp;

    bool minimap_valid;
    MinimapRegion minimap_region;
    cv::Mat minimap_raw;
    cv::Mat minimap_clean;

    bool player_valid;
    PlayerMarkerObservation player;

    std::vector<UiEvent> ui_events;
};
```

后续可以替换启发式检测器、训练模型或人工指定 ROI，而不修改地图和优化模块。

## 6. 小地图运动估计

将小地图帧间运动表示为二维相似变换：

\[
A_k = \begin{bmatrix}sR(\Delta\theta)&\Delta t\\0&1\end{bmatrix}
\]

在锁定方向模式下，初期可退化为平移；在跟随视角模式下，需要同时估计旋转。

建议组合使用：

- ORB/SIFT/SURF 特征匹配；
- 相位相关估计平移；
- log-polar 方法估计旋转和尺度；
- RANSAC 拟合相似变换；
- 运动连续性和置信度检查。

短时位姿累计为：

\[
T_{map,k+1}=T_{map,k}A_k
\]

长序列必须使用回环检测和 SE(2) pose graph 优化，避免累计漂移。

## 7. 视频建图

### 7.1 地图纹理层

将清理后的小地图帧反变换到统一坐标系，生成：

```text
map_texture.png
map_texture_mask.png
```

重叠区域需要使用置信度加权融合，避免视频压缩和动态残留造成明显接缝。

### 7.2 几何与导航层

从地图纹理和主视角中逐步生成：

```text
occupancy_grid
walkable_mask
water_mask
cliff_mask
obstacle_mask
```

第一阶段只生成纹理地图和轨迹；可通行区域识别属于后续导航功能。

### 7.3 片段与回环

视频可能存在剪辑、过场和传送，因此必须维护轨迹片段：

```cpp
struct TrackSegment {
    int id;
    double start_time;
    double end_time;
    std::vector<int> keyframes;
    bool continuous;
    double confidence;
};
```

不同片段之间只有在图像回环、UI 事件或人工控制点确认后才能连接。

## 8. 主视角 VO 与融合

主视角用于补充小地图无法提供的信息：

- 相对旋转；
- 局部场景变化；
- 高度变化；
- 障碍物和地形；
- 跳跃、攀爬、滑翔和游泳状态。

单目 VO 的平移尺度由小地图轨迹校正。初期只融合：

```text
XZ 平面位置
yaw
高度变化事件
相机俯仰角
```

不要求第一版直接解决完整 SE(3) 全局重建。

## 9. 轨迹数据格式

建议保存为 JSON 或二进制轨迹文件：

```json
{
  "timestamp": 125.4,
  "x": 103.2,
  "z": -52.8,
  "yaw": 1.57,
  "height": 0.0,
  "speed": 2.1,
  "confidence": 0.94,
  "segment_id": 3,
  "events": ["quest_prompt"]
}
```

轨迹应保存观测值、优化值和置信度，不能只保存最终坐标，方便后续重新优化。

## 10. 训练与数据策略

采用“启发式生成初始标签 + 人工修正 + 训练模型”的方式。

可自动生成或增强：

- 小地图位置和圆形边界；
- 角色箭头；
- 导航线和任务标记；
- 视频压缩、模糊、缩放和亮度变化；
- 不同分辨率和黑边。

模型只负责检测或分割候选区域，最终结果由几何约束和时序滤波确认。

## 11. 分阶段实现计划

### V1：小地图检测与轨迹提取

- 读取视频和时间戳；
- 固定区域/启发式检测小地图；
- 动态元素遮罩；
- 小地图帧间 SE(2) 配准；
- 输出局部拼接图和轨迹。

### V2：视频自建地图

- 关键帧选择；
- 回环检测；
- SE(2) pose graph；
- 全局地图纹理融合；
- 轨迹置信度和片段管理。

### V3：UI 事件解析

- OCR；
- 图标分类；
- 传送、任务和交互事件；
- 运动状态机。

### V4：主视角融合

- 主视角 VO；
- 小地图尺度校正；
- 相机-角色外参估计；
- 高度和障碍物估计。

### V5：导航与轨迹跟随

- 轨迹重放；
- 目标点查询；
- 路线偏离检测；
- 局部路径规划；
- 任务轨迹数据库。

## 12. 与现有项目的关系

现有模块可以按以下方式演进：

- `capture.*`：扩展为视频帧输入和时间戳管理；
- `minimap_pipeline.*`：承载 ROI 裁剪和小地图清理；
- `minimap_odom.*`：扩展为小地图 SE(2) 帧间运动估计；
- `graph_slam.*`：新增 2D pose graph 或复用因子图框架；
- `surf_loc.*`：改为可选的外部地图全局对齐模块；
- `vo_frontend.*`：处理主视角视觉里程计；
- 新增 `video_parser/`、`map_builder/`、`ui_events/`、`trajectory/` 模块。

推荐新增的目录结构：

```text
include/slam/
  video_frame.h
  video_observation.h
  minimap_detector.h
  minimap_cleaner.h
  player_marker.h
  ui_event.h
  minimap_mapper.h
  trajectory.h

src/
  video_parser.cpp
  minimap_detector.cpp
  minimap_cleaner.cpp
  player_marker.cpp
  ui_event.cpp
  minimap_mapper.cpp
  trajectory.cpp
```

## 13. 第一版验收标准

给定一段锁定方向、无剪辑、连续移动的攻略视频，系统应能够：

1. 自动找到小地图区域；
2. 连续提取有效小地图帧；
3. 屏蔽角色箭头和主要动态 UI；
4. 估计相邻帧的二维运动；
5. 输出可视化拼接地图；
6. 输出带时间戳的角色运动轨迹；
7. 标记低置信度和跟踪中断区间；
8. 不依赖预计算的 `output.png` 或 SURF 特征缓存。
