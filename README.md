# Genshin SLAM

融合 SLAM 定位系统：结合 Genshin Impact 小地图数据与单目摄像头输入，并支持真实视频小地图解析、局部地图拼接与 Socket Viewer。

融合方式（方案 A）：小地图提供角色 2D 位姿 `(x, z, yaw)` 作为全局观测，与视觉里程计（VO）相对位姿融合，在线联合估计相机位姿 `T_cw ∈ SE(3)` 与相机-角色外参 `T_mc ∈ SE(3)`。

数学由 **Sophus**（SE(3) 类型）、**Eigen**（线性代数）、**Ceres 2.2**（图优化 LM + 自动求导）提供，核心 SLAM 代码不再依赖 OpenCV。

## 模块

| 模块 | 文件 | 说明 |
|------|------|------|
| SE(3) 类型 | `sophus` | `SE3d::exp/log/Adj`，右乘扰动，Y-UP |
| 误差状态 EKF | `src/ekf_slam.cpp` | 12 维误差状态，VO 驱动预测，小地图绝对观测 + 帧间里程计；LDLT 增益、Joseph 协方差、注入后协方差重置；带时间戳状态历史与延迟观测重传播 |
| 图优化 SLAM | `src/graph_slam.cpp` | Ceres 因子图：VO/MAP/MAP_ODOM/PRIOR/MARGINAL_PRIOR；解析 Jacobian、Schur 边缘化、Ceres 诊断日志与 Hessian 分析 |
| 小地图视频解析 | `src/minimap_detector.cpp`、`src/minimap_cleaner.cpp`、`src/minimap_pipeline.cpp` | 自动检测小地图 ROI、动态 UI/角色箭头遮罩、质量/置信度输出 |
| 小地图里程计 | `src/minimap_odom.cpp` | ORB + BF ratio + `estimateAffinePartial2D` RANSAC 相似变换，极坐标相位相关 yaw fallback |
| 小地图视频建图 | `src/minimap_mapper.cpp`、`src/pose_graph_2d.cpp`、`src/video_slam_main.cpp` | 关键帧选择、SE(2) 配准、局部回环、2D 位姿图优化、置信度加权纹理拼接；不依赖 `output.png`/SURF |
| 程序化仿真器 | `include/slam/sim/*`、`src/sim/*`、`src/simulator_main.cpp`、`src/simulator_compare.cpp`、`scenarios/*.json` | 程序化世界/轨迹、双视角小地图与 3D 相机/UI/噪声渲染、真值 JSONL、场景配置与误差比较器 |
| Socket 结果发布 | `src/result_protocol.cpp`、`src/result_publisher.cpp`、`viewer/*` | JSON Lines over TCP；有界队列 + latest snapshot；Viewer 支持控制台、原生 Win32 预览窗口、PNG 与真值双流叠加 |
| EKF 测试 | `src/mock_test.cpp` | 圆形轨迹 + 噪声，200 帧；协方差对称性/半正定性检查 |
| 图优化测试 | `src/graph_test.cpp` | 200 帧批量优化 + 无噪声单因子、解析/数值 Jacobian、Schur 边缘化、Hessian 可观测性验证 |
| 延迟观测测试 | `src/delayed_ekf_test.cpp` | 延迟绝对观测/里程计重传播、等距时间戳对齐、历史裁剪与拒绝路径 |
| 小地图/建图测试 | `src/minimap_test.cpp`、`src/mapping_test.cpp` | 检测/清理/里程计；合成闭环轨迹建图 + 回环 + 位姿图 |
| 仿真器测试 | `src/simulator_test.cpp` | 程序化世界/小地图/3D 相机/VO、噪声与 JSON、场景文件解析、内存建图与回环验收 |
| 协议测试 | `src/result_test.cpp` | JSON 往返、坏包拒绝、有界队列、发布/订阅、重连、序列缺口、FullState 覆盖 |
| Viewer 冒烟测试 | `src/viewer_smoke_test.cpp`、`viewer/viewer_window.cpp` | 本地发布/订阅闭环、合成轨迹渲染、可选原生窗口与 PNG 输出 |
| 推导文档 | `docs/derivation.md` | EKF + 图优化完整公式推导 |

## 在线运行流程

`slam_main` 当前按帧执行以下融合流程：

1. 从游戏画面中央裁剪出 VO 输入（避开小地图与大部分 HUD）；
2. ORB 视觉里程计给出相机相对旋转（默认不使用无尺度平移）；
3. EKF 用 VO 做预测；小地图帧间里程计与每 10 帧一次的 SURF 大地图全局定位生成带时间戳观测，进入延迟缓冲；
4. 观测按 `--minimap-delay <s>` 到期后通过延迟 EKF 更新并重传播历史状态（默认 `0` 等价即时更新）；
5. 图优化每 30 帧运行一次，联合优化相机位姿、外参 `T_mc`、VO 与两种小地图因子；
6. 图优化写回前先排空到期观测；写回后可选 `--graph-window <n>` 用 Schur 补边缘化最老位姿；
7. 继续下一帧。

未提供 VO 尺度时（默认 `--vo-scale 0`），VO 只约束旋转；平移由小地图里程计和 SURF 定位提供。

## 真实视频小地图建图（video_slam）

`video_slam` 直接从视频或游戏窗口提取小地图，完成清理、帧间 SE(2) 里程计、关键帧拼接、局部回环检测和 2D 位姿图优化，不需要预计算的大地图 `output.png` 或 SURF 特征缓存。

```powershell
# 视频离线建图
.\build\video_slam.exe --video .\build\synth\game.avi --frames 120 --output-dir .\build\video_output

# 实时窗口建图并同时发布 Socket 结果
.\build\video_slam.exe --window "原神" --publish-port 8765
```

输出文件位于 `--output-dir`（默认 `video_output`）：

- `trajectory.jsonl`：每帧一行，包含 `timestamp`、`x`、`z`、`yaw`、`confidence`、`segment_id`、`valid`、帧质量与配准统计；
- `map_texture.png`：按关键帧置信度加权拼接的局部地图纹理；
- `map_texture_mask.png`：拼接区域覆盖掩码。

常用选项：`--window` / `--foreground`、`--frames <n>`、`--fps <n>`、`--no-loop`、`--no-pose-graph`、`--publish-port <port>`、`--publish-host <host>`、`--publish-linger-ms <ms>`（处理结束后保持发布器存活，便于 Viewer 连接查看快照）、`--realtime` / `--replay`（按视频媒体时间戳播放，供双流 Viewer 联调）。

## 程序化仿真器（Simulator）

`simulator_main` 用同一套角色轨迹和 `T_mc` 外参同时生成小地图与 3D 主相机视角，输出真值 JSONL，供小地图解析、`video_slam`、VO、Socket Viewer 与误差比较器离线/实时联调。

```powershell
# 生成直线场景（视频、地图、真值）
.\build\simulator_main.exe --scenario straight --frames 40 --fps 15 --output-dir .\build\sim_straight

# 用 video_slam 建图并与真值比较
.\build\video_slam.exe --video .\build\sim_straight\video\minimap.avi --output-dir .\build\sim_straight_est
.\build\simulator_compare.exe --truth .\build\sim_straight --estimate .\build\sim_straight_est\trajectory.jsonl `
    --max-minimap-rmse-px 1.0 --max-loop-error-px 2.0

# 嵌套场景文件、UI 遮挡场景
.\build\simulator_main.exe --scenario-file .\scenarios\loop.json --frames 201 --output-dir .\build\sim_loop
.\build\simulator_main.exe --scenario-file .\scenarios\ui_occlusion.json --frames 5 --no-videos --save-frames --output-dir .\build\sim_ui
```

每个场景输出 `video/minimap.avi`、`video/scene.avi`、`video/composite.avi`、`map/*.png`、`map/semantic_map.json`、`truth/poses.jsonl`、`truth/trajectory.jsonl`、`truth/events.jsonl`、`config.json`；`--save-frames` 额外输出 `frames/`（RGB/小地图/合成/深度/语义）。内置场景包括 `straight`、`circle`、`loop`、`figure8`、`teleport`、`follow_view`、`repeat_texture`、`low_texture`、`ui_occlusion`、`delayed_observation`，对应 `scenarios/*.json`。

内置场景默认优先加载 `scenarios/<name>.json`，找不到时回退代码默认值；内置默认值与场景文件保持一致。CLI 参数和场景 JSON 都会做枚举/范围校验，非法的 `--minimap-mode`、`--noise`、`--publish-linger-ms` 或越界 JSON 字段会返回非零退出码（CLI 参数错误为 `2`）。

真值发布常用选项：`--publish-frame sim_world|local_minimap` 选择世界坐标或本地小地图像素坐标，`--publish-linger-ms <ms>`（默认 `300`，范围 `0..600000`）在处理结束后保持发布器存活并排空发送队列，`--realtime` 按媒体时间播放。`local_minimap` 以首帧角色位置为原点、像素为单位；yaw 在 `locked` 小地图模式下保留世界 yaw，在 `follow` 模式下为相对首帧 yaw 的锚定值，便于与 `video_slam` 轨迹直接叠加。

噪声分别施加到 `scene` 与 `minimap`，再叠加 UI 生成 `composite`，每种输出只做一次 JPEG 压缩；`--noise-seed` 同时影响亮度和色度噪声。`truth/poses.jsonl` 同时记录 `timestamp` 与 `observed_timestamp`，带 `timestamp_jitter_ms` 的 `observed_timestamp` 用于真值发布和 `simulator_compare` 的时间戳一致性检查。`scenario.minimap_delay` 当前只写入配置/真值元数据，不会延迟生成的视频或发布流；验证延迟观测链路请对下游使用 `slam_main --minimap-delay`。

双流 Viewer 可同时连接真值发布器与 `video_slam` 估计流，在 PNG/窗口中叠加真值轨迹（白）与估计轨迹（彩）：

```powershell
# 先生成一次媒体，避免实时发布与估计输入之间的启动时序竞争
.\build\simulator_main.exe --scenario loop --frames 201 --output-dir .\build\sim_loop

# 终端 1：先启动 Viewer（支持自动重连）
.\build\socket_viewer.exe --host 127.0.0.1 --port 18866 --truth-host 127.0.0.1 --truth-port 18865 --seconds 20 --render .\build\viewer_dual.png

# 终端 2：真值发布（local_minimap 坐标，publish-linger 保证尾包和 Viewer 连接）
.\build\simulator_main.exe --scenario loop --frames 201 --no-videos --output-dir .\build\sim_loop_pub `
    --publish-port 18865 --publish-frame local_minimap --publish-linger-ms 2000 --realtime

# 终端 3：估计发布（--realtime 按视频时间戳播放）
.\build\video_slam.exe --video .\build\sim_loop\video\minimap.avi --publish-port 18866 `
    --publish-linger-ms 2000 --realtime

# 自动化版本（使用随机可用端口并等待两路流）
.\scripts\viewer_smoke.ps1 -Dual -NoWindow
```

仿真默认视频编码为有损 `mjpg`；需要精确对比时使用 `--video-codec ffv1`，但 FFV1 文件体积很大（201 帧约 117 MB/文件）。

## Socket 结果发布与 Viewer

SLAM 主进程与 Viewer 进程通过 TCP 解耦，第一版协议为 JSON Lines：每行一个 envelope，包含 `magic="GSLAM"`、`version=1`、`type`、`sequence`、`timestamp`、`payload`。支持 `HELLO`、`FULL_STATE`、`POSE`、`TRAJECTORY_APPEND`、`DIAGNOSTICS`、`RESET`、`PING`、`PONG`。

`ResultPublisher` 的估计线程只写有界队列和 latest snapshot，网络线程负责非阻塞收发；Viewer 断开时丢弃高频旧消息而不阻塞估计线程。Viewer 重连后按 `HELLO -> FULL_STATE -> 增量流` 同步完整状态。`stop()` 会等待网络线程在 `stop_drain_timeout_ms`（默认 `1000ms`）内排空已入队消息和客户端发送缓冲，再关闭监听与连接。

`slam_main` 与 `video_slam` 均支持 `--publish-host <host>` / `--publish-port <port>`，可将 EKF/图优化或小地图建图结果直接发布给 Viewer。

```powershell
# 终端 1：启动发布
.\build\video_slam.exe --window "原神" --publish-port 8765

# 终端 2：Viewer 原生预览窗口 + 可选 XZ 轨迹 PNG（不依赖 OpenCV highgui）
.\build\socket_viewer.exe --host 127.0.0.1 --port 8765 --window --seconds 10 --render .\build\viewer.png
```

Viewer 输出连接状态、坐标帧、当前角色/相机位姿、轨迹点数、序列缺口、重连次数、RTT 与诊断信息，并将 XZ 平面轨迹、当前位姿和朝向箭头渲染为 PNG；`--window` 使用原生 Win32 GDI 窗口显示同一画布（`--window-size <px>` 可调，默认 `900`），不依赖 OpenCV `highgui`。传入 `--truth-host` / `--truth-port` 时可同时连接真值流并叠加显示；两路 `coordinate_frame` 不一致时会隐藏真值轨迹/位姿并在状态面板显示 `WARNING: frame mismatch; truth overlay hidden`。
控制台与预览窗口均支持键盘命令：`p` / 空格暂停或继续显示刷新，`r` 请求 `FULL_STATE`，`c` 清空本地轨迹，`q` 退出。

## 测试视频与 Viewer 冒烟

`scripts/fetch_test_videos.ps1` 可将三段公开 1080p 测试视频截取到被忽略的 `build/test_videos/`（需要网络与 `ffmpeg`，首次会下载 `yt-dlp.exe` 到 `build/tools/`）：

- `genshin_bilibili_run.mp4`：30 秒实机跑图，左上角小地图清晰，适合检测与 Viewer 冒烟；
- `genshin_explore_30s.mp4`：30 秒实机移动探索，小地图偏暗/低纹理，用于真实鲁棒性样本；
- `yaoyao_showcase_20s.mp4`：20 秒角色演示（无小地图），用作负样本。

```powershell
# 下载/更新测试视频（已存在则跳过；-Force 强制重下）
.\scripts\fetch_test_videos.ps1

# 确定性 Viewer 冒烟（本地发布器 + ViewerClient + 渲染器）
.\build\viewer_smoke_test.exe --render .\build\viewer_smoke.png
.\build\viewer_smoke_test.exe --window --seconds 2

# 端到端冒烟：video_slam 发布真实视频结果，socket_viewer 打开测试窗口
.\scripts\viewer_smoke.ps1
.\scripts\viewer_smoke.ps1 -NoWindow
.\scripts\viewer_smoke.ps1 -Video .\build\test_videos\genshin_bilibili_run.mp4

# 冒烟测试时附带可见 Viewer 窗口
.\scripts\test.ps1 -Window
```

## 构建与运行

```powershell
# 一键配置 + 构建（MSYS2 UCRT64 + Ninja）
.\scripts\build.ps1

# 手动方式
. .\scripts\env.ps1
cmake --preset msys2-ucrt64
cmake --build --preset msys2-ucrt64

# 运行冒烟测试（自动设置 DLL PATH）
.\scripts\test.ps1

# 单独运行
. .\scripts\env.ps1
.\build\mock_test.exe          # EKF
.\build\graph_test.exe         # 图优化
.\build\delayed_ekf_test.exe   # 延迟观测重传播
.\build\minimap_test.exe .\build\synth\game.avi  # 小地图解析/里程计
.\build\mapping_test.exe       # 小地图视频建图 + SE(2) 位姿图
.\build\result_test.exe        # JSONL 协议 + Socket 发布/重连
.\build\viewer_smoke_test.exe --render .\build\viewer_smoke.png  # Viewer 冒烟
.\build\simulator_test.exe     # Simulator 核心/场景/建图测试（需在仓库根目录运行）

# 《原神》大地图（output.png）是必需输入，仓库内不包含该文件
# 默认读取工作目录下的 output.png，也可用 --map 指定任意路径
# 首次运行会生成 bigmap_features.bin，约 5 秒；后续直接加载缓存

# 实时窗口定位（游戏使用窗口化/无边框模式，且不要最小化）
.\build\slam_main.exe --window "原神" --map "D:\maps\output.png" --fps 30

# 按前台窗口捕获：启动后 3 秒内切回游戏
.\build\slam_main.exe --foreground --map "D:\maps\output.png"

# 仅验证窗口截屏与 ROI
.\build\capture_test.exe --window "原神" --frames 10

# 查看所有参数
.\build\slam_main.exe --help

# 真实视频建图与 Socket Viewer
.\build\video_slam.exe --video .\build\synth\game.avi --frames 120 --output-dir .\build\video_output
.\build\video_slam.exe --window "原神" --publish-port 8765
.\build\socket_viewer.exe --host 127.0.0.1 --port 8765 --seconds 10 --render .\build\viewer.png

# Simulator 端到端
.\build\simulator_main.exe --scenario-file .\scenarios\straight.json --output-dir .\build\sim_straight
.\build\video_slam.exe --video .\build\sim_straight\video\minimap.avi --output-dir .\build\sim_straight_est
.\build\simulator_compare.exe --truth .\build\sim_straight --estimate .\build\sim_straight_est\trajectory.jsonl --max-minimap-rmse-px 1.0 --max-loop-error-px 2.0
```

常用运行选项：

| 选项 | 说明 |
|------|------|
| `--map <path>` | 大地图 PNG（必需；支持任意尺寸，内部按 4x 降采样） |
| `--cache <path>` | SURF 特征缓存，默认 `bigmap_features.bin` |
| `--no-vo` | 关闭单目 VO |
| `--vo-focal <px>` | 指定 VO 焦距；`0` 表示按裁剪宽度自动估计 |
| `--vo-scale <s>` | VO 单位平移尺度；`0` 表示只用旋转 |
| `--no-graph` | 关闭图优化（仅保留 EKF） |
| `--graph-every <n>` | 每 n 帧优化一次图；`0` 表示只建图不优化 |
| `--graph-window <n>` | 图优化滑动窗口保留 n 个位姿节点；`0` 表示不限制（不边缘化） |
| `--minimap-delay <s>` | 模拟小地图观测延迟（秒）；`0` 表示即时更新 |
| `--publish-host <host>` | Socket 发布绑定地址，默认 `127.0.0.1` |
| `--publish-port <port>` | JSONL TCP 发布端口；`0` 表示关闭发布 |

依赖统一位于 `D:\Path`：

- `D:\Path\msys64\ucrt64` — MinGW-w64 GCC 16.2、Eigen 5.0.1、Ceres 2.2.0、glog、SuiteSparse
- `D:\Path\sophus` — Sophus 1.24.6（header-only）
- `D:\Path\opencv` — OpenCV 4.14.0（MinGW + nonfree SURF）

CMake 通过 `find_package` 自动解析依赖。消费者需定义 `SOPHUS_USE_BASIC_LOGGING=1` 与 `GLOG_USE_GLOG_EXPORT=1`。

窗口捕获通过 BitBlt 抓取客户区，支持窗口标题精确/部分匹配和前台窗口模式。
独占全屏或最小化窗口无法捕获；实时模式默认 30 FPS，`--frames` 可设置退出帧数。

当前机器上的 MSYS2 `gnupg 2.4.9` 存在 `gpg-agent` IPC 已知问题，`pacman.conf`
暂时使用 `SigLevel = Never`。后续添加软件包时请确认来源；上游修复后应恢复签名校验。

## Mock 测试结果

（200 帧圆形轨迹 r=5m，VO 噪声 0.02m / 0.005rad，小地图绝对观测 1Hz（0.15m / 0.05rad），小地图帧间里程计 10Hz（0.02m / 0.01rad））

| 指标 | EKF | 图优化 |
|------|-----|--------|
| Camera ATE | 0.24 m | **0.13 m** |
| Character ATE | 0.27 m | **0.12 m** |
| 外参平移误差 | **0.07 m** | 0.08 m |
| 外参旋转误差 | **1.20 deg** | 3.96 deg |

小地图帧间里程计将 EKF 的 Camera ATE 从 0.51m（仅绝对观测）降到 0.24m，图优化从 0.19m 降到 0.13m：它提供与 VO 独立的高频相对约束，显著抑制帧间漂移。

图优化因联合重线性化位姿更准；EKF 顺序处理、内存 O(1)，二者在观测足够时均可收敛。

Ceres 在 14 次迭代触发 function tolerance（`CONVERGENCE`），chi2 从 4026.67 降至 681.19。
无噪声单因子残差 `< 1e-12`，解析/数值 Jacobian 误差 `< 1e-5`；无先验 Hessian
零空间维数为 7（全局 Y、外参 Y、外参局部 roll/pitch 及全局 yaw/外参前向平移耦合方向）。
`graph_test` 会在任一验证失败时返回非零退出码。

真实视频链路验证：

- `minimap_test`：合成 1080p 视频检测到小地图中心约 `(168,124)`、半径约 `105 px`，清理与 ORB 相似变换里程计通过；
- `mapping_test`：81 帧合成闭环轨迹最大误差约 `0.42 px`，41 个关键帧、37 次回环，拼接地图 `431x431`；
- `result_test`：协议往返、坏包拒绝、有界队列、发布/订阅、断线重连、序列缺口、`FULL_STATE` 覆盖与 `stop()` 队列排空全部通过；
- `video_slam` 120 帧合成视频输出 60 个关键帧、2 次回环，地图 `802x802`，`trajectory.jsonl` 每行可解析。
- `viewer_smoke_test`：本地发布/订阅握手、合成轨迹、PNG 与原生窗口绘制通过，坐标帧不一致时隐藏真值叠加并在状态面板告警；`viewer_smoke.ps1` 使用 `genshin_bilibili_run.mp4` 时 Viewer 收到 616 条消息并输出轨迹图。
- 真实视频检测现状：`genshin_bilibili_run.mp4` 300/300 帧检测有效；`genshin_explore_30s.mp4` 仅 29/300 帧有效（深色/低纹理小地图），真实攻略视频的检测鲁棒性仍需继续调参。

程序化仿真器验收（`simulator_test` + 端到端 smoke）：

- `simulator_test`：straight 内存建图 RMSE `0.51 px`，loop 内存建图 RMSE `0.41 px`、final `0.26 px`；3D 相机 VO 跟踪 `25/26` 帧、平均内点 `373`；内置默认场景与 `scenarios/*.json` 对齐，非法场景/CLI 参数被拒绝；
- straight 40 帧端到端：`40/40` 有效，raw RMSE `0.38 px`、max `0.78 px`、final `0.78 px`，similarity aligned RMSE `0.20 px`，真值契约平移 `0.0000 m` / 旋转 `0.0000 deg`；VO ATE `0.0188 m`、平均内点 `643`；
- 嵌套 `scenarios/loop.json` 201 帧端到端：`201/201` 有效、14 个关键帧、10 次回环，raw RMSE `0.75 px`、max `1.65 px`、final `0.48 px`，similarity aligned RMSE `0.33 px`；
- medium noise 40 帧端到端：`40/40` 有效，raw RMSE `3.63 px`，max timestamp diff `0.0149 s`，噪声与时间戳抖动实际进入媒体/真值流；
- `scenarios/ui_occlusion.json` 输出 10 个自定义事件（任务文本、导航/队友标记、交互提示、小地图遮挡）；
- 双流 Viewer 可同时连接真值流与估计流，两路各收到 40 个轨迹点并渲染叠加轨迹 PNG。

## 已知问题

- **外参 `T_mc` 的 Y 平移及局部 roll/pitch 不可观测**：纯平面运动 + `(x,z,yaw)` 小地图观测下，Hessian 零空间还包括全局 Y 及全局 yaw/外参前向平移耦合方向。图优化需外参先验因子，EKF 需 Q 随机游走保持可辨识。
- 滑动窗口需显式 `--graph-window <n>` 启用；默认不边缘化，图规模随帧数增长。反复边缘化会累积线性化误差。
- 延迟观测（`docs/derivation.md` §2.5）已实现并通过 `delayed_ekf_test`；`slam_main` 已通过 `--minimap-delay` 接入缓冲，图优化写回前会先排空待处理观测（默认 `0` 等价即时更新）。
- Simulator 场景中的 `minimap_delay` 目前仅作为配置/真值元数据记录，不会实际延迟 `minimap.avi` 或发布流；延迟观测链路仍需在下游调用 `slam_main --minimap-delay` 验证。
- VO 的平移没有公制尺度；未标定 `--vo-scale` 时默认只融合旋转，避免尺度污染。
- 小地图帧间里程计在低纹理或“跟随视角”小地图设置下 yaw 仍不可靠，建议使用“锁定方向”小地图。
- `socket_viewer` 不依赖 OpenCV `highgui`；Windows 下可通过 `--window` 打开原生 GDI 预览窗口，非 Windows 平台仅支持控制台 + PNG。
- BitBlt 仅能捕获可见的窗口化/无边框游戏；独占全屏、最小化窗口或被遮挡区域无法保证捕获。
- Simulator 为程序化 2.5D 渲染，不追求真实光影/材质；小地图检测器面向固定参考几何，真实游戏效果仍需实机视频验证。
- Simulator 默认 `mjpg` 为有损压缩，精度对比建议用 `--video-codec ffv1`；FFV1 无损文件较大（201 帧约 117 MB/文件）。

## 下一步（见 `todo.md`）

1. 摄像头标定（特征点检测 + subpix，交互式 UI）
2. 运行 SLAM（mask、视频、实时摄像头）
