# AGENTS.md — Genshin SLAM

## 项目状态
中期。构建系统与主要测试已就绪；已按 `docs/handoff.md` 完成公式统一、EKF 稳定性、
Schur 边缘化与 Jacobian/Hessian/Ceres 诊断，并按 `docs/handoff2.md` 完成真实视频
小地图解析、小地图视频建图、延迟观测重传播与 JSONL Socket Viewer；并已按
`docs/simulator-handoff.md` 完成程序化双视角 Simulator、场景配置、误差比较器与双流 Viewer；
无 CI、无独立测试框架。

## 项目目标
融合 SLAM 定位系统，结合 Genshin Impact（3D 开放世界游戏）中的小地图数据与单目摄像头输入。融合方式（方案 A）：小地图提供的 2D 位姿 `(x, z, yaw)` 作为全局观测，与视觉里程计（VO）相对位姿融合，在线联合估计相机位姿 `T_cw` 与相机-角色外参 `T_mc`。

## 数学库（取代原手写 se3.cpp）
- **Sophus** — SE(3) 类型（`SE3d::exp` / `log` / `Adj`），右乘扰动约定，Y-UP
- **Eigen** — 矩阵 / 向量运算
- **Ceres Solver 2.2** — 图优化 LM 求解器，`AutoDiffCostFunction` 自动求导（边缘化先验用 `DynamicAutoDiffCostFunction`）
- 头文件：`#include <sophus/se3.hpp>`，`#include <Eigen/Core>`，`#include <ceres/ceres.h>`

## 构建
- 目标平台：Windows，MSYS2 UCRT64（MinGW-w64 GCC 16.2），**C++17**
- 依赖：
  - `D:\Path\msys64\ucrt64` — Eigen 5.0.1、Ceres 2.2.0、glog 0.7.1、SuiteSparse 7.14.1
  - `D:\Path\sophus` — Sophus 1.24.6，头文件位于仓库根目录（`sophus/se3.hpp`）
  - `D:\Path\opencv` — OpenCV 4.14.0，MinGW 构建，启用 `OPENCV_ENABLE_NONFREE=ON` 以支持 SURF
- 消费者必须定义 `SOPHUS_USE_BASIC_LOGGING=1` 和 `GLOG_USE_GLOG_EXPORT=1`
- OpenCV 已从核心库移除；VO、小地图定位和标定目标按需链接
- `viewer_ui` 在 Windows 下额外链接 `gdi32` / `user32`（原生 Viewer 窗口），仍不使用 OpenCV highgui
- 运行前需将 `D:\Path\msys64\ucrt64\bin` 与 `D:\Path\opencv\x64\mingw\bin` 加入 PATH

## 源代码结构
- `src/calibration/` — 摄像头标定（C++ / Python），`test.py` 含硬编码 Linux 路径
- `src/vo_frontend.cpp` + `include/slam/vo_frontend.h` — VO 前端（ORB 匹配 + 本质矩阵位姿估计）
- `src/ekf_slam.cpp` + `include/slam/ekf_slam.h` — 误差状态 EKF（Sophus/Eigen；LDLT 增益、Joseph 协方差、误差注入后协方差重置；可选带时间戳状态历史与延迟观测重传播）
- `src/graph_slam.cpp` + `include/slam/graph_slam.h` — Ceres 因子图（VO/MAP/MAP_ODOM/PRIOR/MARGINAL_PRIOR；解析 Jacobian、Schur 边缘化、Ceres 迭代日志、Gauss-Newton Hessian）
- `src/pose_graph_2d.cpp` + `include/slam/pose_graph_2d.h` — Ceres SE(2) 位姿图（关键帧里程计边 + 回环边，`SPARSE_NORMAL_CHOLESKY`）
- `include/slam/types.h` — 常用类型别名（SE3、Matrix6/12、MapObs、SE2）
- `include/slam/video_frame.h` — 带时间戳与帧号的视频帧结构
- **小地图定位（cvAutoTrack 移植）**
  - `include/slam/capture.h` + `src/capture.cpp` — Capture 抽象层（VideoCapture + BitBlt 窗口客户区截屏，DPI 感知，标题精确/部分匹配，前台窗口模式；`readFrame()` 输出时间戳/帧号）
  - `include/slam/minimap_detector.h` + `src/minimap_detector.cpp` — 固定分辨率下启发式小地图圆检测（参考中心 `(168,124)`、半径 ~107 px，支持小幅搜索与置信度）
  - `include/slam/minimap_cleaner.h` + `src/minimap_cleaner.cpp` — 动态 UI/边框/角色箭头遮罩、图像质量评估与玩家朝向估计
  - `include/slam/minimap_pipeline.h` + `src/minimap_pipeline.cpp` — 小地图在线解析（检测 → 裁剪 → 清理 → 质量/置信度输出）
  - `include/slam/video_observation.h` — 小地图观测结构（raw/clean/mask/player/quality）
  - `include/slam/map_store.h` + `src/map_store.cpp` — 大地图分块 SURF 特征缓存（output.png 12288²→3072² gray，分块+边界扩展+自研二进制缓存 file）
  - `include/slam/surf_loc.h` + `src/surf_loc.cpp` — SURF 小地图→大地图全局定位（BF + 逐轴线性尺度模型 + RANSAC 式剔除，误差 ~2px）
  - `include/slam/minimap_odom.h` + `src/minimap_odom.cpp` — 小地图帧间里程计（ORB + BF ratio + `estimateAffinePartial2D` RANSAC 相似变换，极坐标相位相关作为 yaw fallback）
  - `include/slam/minimap_mapper.h` + `src/minimap_mapper.cpp` — 小地图视频建图（关键帧选择、SE(2) 配准、局部回环、位姿图优化、置信度加权纹理拼接、片段标记）
  - `src/video_slam_main.cpp` — 真实视频/窗口建图入口（不依赖 `output.png`/SURF；输出 `trajectory.jsonl`、`map_texture.png`、`map_texture_mask.png`；可选 Socket 发布、`--publish-linger-ms` 与 `--realtime`/`--replay` 媒体时间播放）
  - `src/slam_main.cpp` — 全管线（视频/窗口输入 → 中央裁剪 VO → 带时间戳 EKF 预测 → 小地图观测缓冲 → 延迟更新/重传播 → Ceres 图优化 → 写回 EKF），支持 `--window` / `--foreground` / `--graph-window` / `--minimap-delay` / `--publish-port`
  - `src/capture_test.cpp` / `map_test.cpp` / `surf_test.cpp` / `cache_check.cpp` — 各模块验证
- **Socket 结果发布 / Viewer**
  - `include/slam/result_snapshot.h` + `include/slam/result_protocol.h` + `src/result_protocol.cpp` — 协议结构、自研轻量 JSON 编解码与 JSON Lines envelope
  - `include/slam/result_publisher.h` + `src/result_publisher.cpp` — 非阻塞 TCP 发布器（有界队列 + latest snapshot + 网络线程、多客户端、握手补发 FullState；`stop()` 在 `stop_drain_timeout_ms` 内排空队列与发送缓冲）
  - `viewer/viewer_client.h` + `viewer/viewer_client.cpp` — TCP 客户端、自动重连、HELLO/FULL_STATE、PING/PONG RTT 与序列缺口统计
  - `viewer/viewer_renderer.h` + `viewer/viewer_renderer.cpp` — XZ 轨迹/位姿/状态面板渲染与 PNG 输出（无 highgui；支持估计 + 真值双流叠加，坐标帧不一致时隐藏真值并显示警告）
  - `viewer/viewer_window.h` + `viewer/viewer_window.cpp` — Win32 GDI 原生预览窗口（缩放绘制、键盘事件、关闭检测；非 Windows 为安全 stub）
  - `viewer/viewer_main.cpp` — `socket_viewer` 入口（控制台、`--window` 预览、`--render` PNG 与 `--truth-host`/`--truth-port` 真值流）
- **程序化仿真器（Simulator）**
  - `include/slam/sim/` + `src/sim/` — 程序化世界/语义图与障碍掩码、轨迹生成、锁定/跟随小地图渲染、3D 相机/深度/语义渲染、UI 事件与噪声模型、真值 JSONL、场景 JSON 解析
  - `src/simulator_main.cpp` — 双视角视频与真值生成入口（`minimap.avi` / `scene.avi` / `composite.avi`、`poses.jsonl`、地图、可选 Socket 真值发布；支持 `--scenario-file` / `--realtime` / `--publish-frame` / `--publish-linger-ms`，严格校验 CLI 与场景字段）
  - `src/simulator_compare.cpp` — 真值 vs 估计比较器（小地图 RMSE/max/final、旋转/时间戳一致性、阈值退出码、JSON 报告）
  - `src/simulator_test.cpp` — Simulator 核心、建图、VO、噪声/JSON 与场景文件测试
  - `scenarios/*.json` — straight / circle / loop / figure8 / teleport / follow_view / repeat_texture / low_texture / ui_occlusion / delayed_observation 场景；内置默认场景优先读取对应 JSON，缺失时回退代码默认值，两者保持一致
- `src/mock_test.cpp` / `graph_test.cpp` / `delayed_ekf_test.cpp` / `vo_test.cpp` — 后端与 VO 测试
- `src/minimap_test.cpp` / `mapping_test.cpp` / `result_test.cpp` / `viewer_smoke_test.cpp` — 视频解析、建图、Socket 协议与 Viewer 冒烟测试
- `scripts/fetch_test_videos.ps1` — 下载/截取 3 段公开 1080p 测试视频到 `build/test_videos/`（已忽略）
- `scripts/viewer_smoke.ps1` — `video_slam` 发布 + `socket_viewer` 窗口/无窗口端到端冒烟
- `docs/derivation.md` — 公式推导（EKF + 图优化）
- `CMakePresets.json` — MSYS2 UCRT64 + Ninja 构建预设
- `scripts/env.ps1` / `build.ps1` / `test.ps1` — 环境、构建与冒烟测试脚本

## 小地图定位要点
- 世界坐标单位为米：`output.png` 原始像素 / `2.557 px/m`；SURF 输出为工作像素，需再乘 `store.scale()`（当前工作图 4x 降采样）
- SURF 定位输出工作像素；`fitScaleOffset` 用逐轴线性模型 `p_min = A*p_map - B`（注意 B 符号：`B = A*mean(map) - mean(min)`）
- `SurfLocator::locate()` 的 `out_scale` 对外返回 `map working px / minimap px`（内部拟合值 `A` 的倒数）
- 特征缓存存于 `bigmap_features.bin`（9305 特征，首次提取 ~5s，后续秒载）
- 小地图图像位移与角色运动方向相反；帧间里程计取负号后 × `out_scale` = 地图位移
- 大地图 `output.png` 不随仓库提供；默认读取当前工作目录下的 `output.png`，不存在时必须用 `--map` 指定
- 测试视频 `F:\Backup\录屏\原神 2022-01-03 11-14-53.mp4`（全程含小地图）

## Socket 结果协议
- 传输为 JSON Lines over TCP：每行一个 JSON envelope，字段 `magic="GSLAM"`、`version=1`、`type`、`sequence`、`timestamp`、`payload`
- 消息类型：`HELLO`、`FULL_STATE`、`POSE`、`TRAJECTORY_APPEND`、`DIAGNOSTICS`、`RESET`、`PING`、`PONG`
- `ResultPublisher` 的估计线程只写有界队列与 latest snapshot，网络线程负责序列化和非阻塞 socket 收发；队列溢出丢旧，保留最新位姿/诊断
- `ResultPublisher::stop()` 在停止后由网络线程继续排空队列和客户端发送缓冲，直到为空或达到 `stop_drain_timeout_ms`（默认 1000ms）后关闭连接
- 新 Viewer 先收到服务端 `HELLO`，发送 `HELLO` 后服务端立即补发 `FULL_STATE`，再接增量 `POSE`/`TRAJECTORY_APPEND`/`DIAGNOSTICS`
- `ViewerClient` 自动重连、发送 `PING` 测 RTT、统计序列缺口；`FULL_STATE` 覆盖本地状态，`RESET` 可清空轨迹
- OpenCV 构建未包含 `highgui`：`socket_viewer` 输出控制台状态，可用 `--render <png>` 输出 PNG，或用 `--window` / `--window-size <px>` 打开原生 Win32 GDI 预览窗口
- `socket_viewer` 控制台与窗口按键：`p`/空格暂停或继续显示，`r` 请求 `FULL_STATE`，`c` 清空本地轨迹，`q` 退出
- `viewer_smoke_test` 用临时端口验证发布/订阅、合成轨迹、渲染与可选窗口；`scripts/viewer_smoke.ps1` 用真实视频做端到端窗口冒烟

## 约定
- SE(3)：右乘扰动；坐标系 Y-UP；小地图观测 `[x, z, yaw]`，yaw = atan2(R(0,2), R(2,2))
- VO 残差统一为 `r_vo = log(T_i^{-1} T_j ΔT^{-1})`，测量约定 `T_j = T_i ΔT`；不可写成 `log(ΔT^{-1} T_i^{-1} T_j)`
- 小地图帧间里程计残差 `r_odom = [h(T_j T_mc) - h(T_i T_mc)] - Δ_meas`，yaw 差分需角度归一化；因子显式连接 `T_mc`（一般不可视为与之无关）
- 所有因子残差含 `sqrt_info` 白化（`evaluate` 用 info 二次型）
- 图优化使用 `SPARSE_NORMAL_CHOLESKY`；`GraphSLAM::optimize(..., verbose)` 输出迭代 cost/grad/step 与终止原因，`lastSolveSummary()` 可查询
- `GraphSLAM::marginalize(idx)` 通过 Schur 补在所有相邻剩余节点上注入 `MARGINAL_PRIOR`；`slam_main --graph-window <n>` 可选启用滑动窗口
- `GraphSLAM::computeHessian()` 在右乘扰动切空间给出稠密 Gauss-Newton Hessian，可用于可观测性分析
- EKF 更新：`S` 用 LDLT 求解并检查正定；Joseph 形式更新后执行 `P = 0.5(P+P^T)` 与误差注入协方差重置 `P <- G_reset P G_reset^T`（`G_reset = diag(Jr(δξ_cw), Jr(δξ_mc))`）
- `EKFSLAM::setState()` 用于图优化后写回，并重置帧间里程计参考
- 延迟观测：带时间戳 `init(..., timestamp)` 或 `setHistoryEnabled(true, timestamp)` 开启历史；`predict(..., timestamp)` 追加状态；`updateDelayed` / `updateMinimapOdomDelayed` 按最近时间戳对齐（等距容差内优先较新状态），更新目标历史后重传播到队尾；无历史时旧即时 API 不分配历史
- `slam_main` 已接入延迟观测缓冲：小地图里程计/SURF 观测带采集时间戳入队，按 `--minimap-delay <s>` 到期后通过延迟 API 应用；图优化写回 `setState()` 前会排空待处理队列，循环结束时也会排空
- 小地图视频建图使用 SE(2) 相对约束 `M^{-1}(T_i^{-1}T_j)`（平移 + `SO(2)` 角度），回环仅在局部搜索半径内且配准误差/内点数通过阈值时加入；纹理按置信度加权拼接
- `video_slam` 输出的 `trajectory.jsonl` 每帧一行（`timestamp`、`x`、`z`、`yaw`、`confidence`、`segment_id`、`valid` 等），坐标系为 `local_minimap`（像素单位，首帧角色位于原点）
- Simulator 真值约定：`T_mw = T_cw * T_mc`；世界/小地图像素坐标 x 向右、z 向下，角色前向为局部 `+Z`；默认 1280×720 下缩放后 `px_per_m = 2.6667`；噪声分别施加到 scene 与 minimap，再叠加 UI 生成 composite；`timestamp_jitter_ms` 通过 `observed_timestamp` 进入真值发布与比较器
- `simulator_main --publish-frame local_minimap` 与 `video_slam` 均以首帧角色为原点、像素为单位：`locked` 小地图模式下 yaw 为世界 yaw，`follow` 模式为相对首帧 yaw 的锚定值；`--publish-linger-ms` 默认 300ms，结束后保持发布器存活并排空队列；`video_slam --realtime`（或 `--replay`）按媒体时间播放供联调
- 场景文件与 CLI 严格校验：`defaultScenario()` 优先加载 `scenarios/<name>.json`，后备默认值与 JSON 对齐；非法 CLI 参数退出码为 2，越界 JSON 字段加载失败
- 双流 Viewer 仅在两路 `coordinate_frame` 一致时叠加真值；不一致时隐藏真值轨迹/位姿并显示 `WARNING: frame mismatch`
- 顶部新增符号/依赖时同步更新 `AGENTS.md`

## 关键命令
```powershell
# 一键构建（内部执行 env + CMake preset）
.\scripts\build.ps1

# 手动配置 / 构建
. .\scripts\env.ps1
cmake --preset msys2-ucrt64
cmake --build --preset msys2-ucrt64

# 运行 mock 测试
.\scripts\test.ps1
.\build\mock_test.exe     # EKF
.\build\graph_test.exe    # 图优化
.\build\delayed_ekf_test.exe   # 延迟观测/重传播
.\build\minimap_test.exe .\build\synth\game.avi  # 小地图检测/清理/里程计
.\build\mapping_test.exe       # 小地图视频建图 + SE(2) 位姿图
.\build\result_test.exe        # JSONL 协议 + Socket 发布/重连
.\build\viewer_smoke_test.exe --render .\build\viewer_smoke.png  # Viewer 冒烟
.\build\viewer_smoke_test.exe --window --seconds 2              # 带原生测试窗口
.\build\simulator_test.exe     # Simulator 核心/场景/建图测试（在仓库根目录运行）

# 运行 VO 视频测试（需 OpenCV DLL）
. .\scripts\env.ps1
.\build\vo_test.exe [视频路径]

# 实时窗口定位（窗口化/无边框，不可最小化）
.\build\slam_main.exe --window "原神" --map "D:\maps\output.png" --fps 30
.\build\slam_main.exe --foreground --map "D:\maps\output.png"
.\build\slam_main.exe --window "原神" --map "D:\maps\output.png" --graph-window 30
.\build\slam_main.exe --window "原神" --map "D:\maps\output.png" --publish-port 8765
.\build\slam_main.exe --video .\build\synth\game.avi --map .\build\synth\map.png --cache .\build\synth\features4096.bin --frames 20 --minimap-delay 0.2

# 小地图定位模块测试
.\build\capture_test.exe   # ROI 裁剪验证（视频）
.\build\capture_test.exe --window "原神" --frames 10  # 窗口截屏验证
.\build\map_test.exe       # 大地图特征缓存
.\build\surf_test.exe      # SURF 全局定位精度
.\build\slam_main.exe      # 全管线（视频驱动）

# 真实视频小地图建图（不依赖 output.png/SURF）
.\build\video_slam.exe --video .\build\synth\game.avi --frames 120 --output-dir .\build\video_output
.\build\video_slam.exe --window "原神" --publish-port 8765

# 测试视频与 Viewer 端到端冒烟
.\scripts\fetch_test_videos.ps1
.\scripts\viewer_smoke.ps1
.\scripts\viewer_smoke.ps1 -NoWindow
.\scripts\viewer_smoke.ps1 -Dual -NoWindow
.\scripts\test.ps1 -Window
.\scripts\test.ps1 -NoWindow

# Socket Viewer（控制台 + 原生窗口 + PNG 渲染；无 highgui）
.\build\socket_viewer.exe --host 127.0.0.1 --port 8765 --window --seconds 10 --render .\build\viewer.png

# Simulator：生成双视角、比较估计与双流 Viewer
.\build\simulator_main.exe --scenario-file .\scenarios\straight.json --output-dir .\build\sim_straight
.\build\video_slam.exe --video .\build\sim_straight\video\minimap.avi --output-dir .\build\sim_straight_est
.\build\simulator_compare.exe --truth .\build\sim_straight --estimate .\build\sim_straight_est\trajectory.jsonl --max-minimap-rmse-px 1.0 --max-loop-error-px 2.0
.\build\simulator_main.exe --scenario-file .\scenarios\loop.json --frames 201 --output-dir .\build\sim_loop
.\build\simulator_main.exe --scenario-file .\scenarios\ui_occlusion.json --frames 5 --no-videos --save-frames --output-dir .\build\sim_ui

# 双流 Viewer（先生成媒体，先启动 Viewer，再启动带 linger 的两路发布器）
.\build\simulator_main.exe --scenario loop --frames 201 --output-dir .\build\sim_loop
.\build\socket_viewer.exe --host 127.0.0.1 --port 18866 --truth-host 127.0.0.1 --truth-port 18865 --seconds 20 --render .\build\viewer_dual.png
.\build\simulator_main.exe --scenario loop --frames 201 --no-videos --output-dir .\build\sim_loop_pub --publish-port 18865 --publish-frame local_minimap --publish-linger-ms 2000 --realtime
.\build\video_slam.exe --video .\build\sim_loop\video\minimap.avi --publish-port 18866 --publish-linger-ms 2000 --realtime
```

MSYS2 当前 `gnupg 2.4.9` 的 `gpg-agent` 在本机存在已知 IPC 问题，因此
`D:\Path\msys64\etc\pacman.conf` 暂时使用 `SigLevel = Never`。后续安装包时
需注意来源，待上游修复后恢复 `SigLevel = Required` 并重建 keyring。

## 已知问题
- 外参 `T_mc` 的 Y 平移、局部 roll/pitch 在纯平面轨迹 + 小地图 yaw 观测下不可观测；Hessian 零空间还包含全局 Y 及全局 yaw/外参前向平移耦合方向，需靠先验约束
- 延迟观测 API 与重传播已实现并通过 `delayed_ekf_test`；`slam_main` 已接入 `--minimap-delay` 缓冲（默认 0，等价即时更新），图优化 `setState()` 会先排空待处理观测
- 滑动窗口需显式 `--graph-window` 启用；反复边缘化会累积线性化误差，窗口大小需按精度/算力权衡
- `SurfLocator::locateNear()` 仍回退全局匹配（连续局部 ROI 匹配未实现；低纹理区域全局匹配会失败）
- `MinimapOdom` 的相似变换 yaw 在低纹理/`跟随视角`小地图设置下仍不可靠（cvAutoTrack 同样仅支持 `锁定方向`）
- `socket_viewer` 不依赖 OpenCV `highgui`；Windows 下支持 `--window` 原生 GDI 预览窗口，非 Windows 仅控制台 + PNG
- 真实视频检测鲁棒性仍需调参：`genshin_bilibili_run.mp4` 300/300 帧有效，`genshin_explore_30s.mp4` 仅 29/300 帧有效（深色/低纹理小地图）
- BitBlt 仅能捕获可见的窗口化/无边框游戏；独占全屏、最小化窗口或被遮挡区域无法保证捕获
- Simulator 为程序化 2.5D 渲染，不追求真实光影/材质；小地图检测器面向固定参考几何，真实游戏效果仍需实机视频验证
- Simulator 场景的 `minimap_delay` 目前仅作为 config/truth 元数据记录，不会实际延迟 `minimap.avi` 或发布流；延迟观测链路需在下游使用 `slam_main --minimap-delay` 验证
- Simulator 默认 `mjpg` 为有损压缩，精度对比建议用 `--video-codec ffv1`；FFV1 无损体积很大（201 帧约 117 MB/文件）

## 前置任务（来自 `todo.md`）
1. 摄像头标定（特征点检测 + subpix，交互式 UI）
2. 运行 SLAM（mask、视频、实时摄像头）
