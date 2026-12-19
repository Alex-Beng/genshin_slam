# AGENTS.md — Genshin SLAM

## 项目状态
中期。构建系统、EKF 与图优化 mock 测试已就绪；无 CI、无独立测试框架。

## 项目目标
融合 SLAM 定位系统，结合 Genshin Impact（3D 开放世界游戏）中的小地图数据与单目摄像头输入。融合方式（方案 A）：小地图提供的 2D 位姿 `(x, z, yaw)` 作为全局观测，与视觉里程计（VO）相对位姿融合，在线联合估计相机位姿 `T_cw` 与相机-角色外参 `T_mc`。

## 数学库（取代原手写 se3.cpp）
- **Sophus** — SE(3) 类型（`SE3d::exp` / `log` / `Adj`），右乘扰动约定，Y-UP
- **Eigen** — 矩阵 / 向量运算
- **Ceres Solver 2.2** — 图优化 LM 求解器，`AutoDiffCostFunction` 自动求导（取代手写数值雅可比）
- 头文件：`#include <sophus/se3.hpp>`，`#include <Eigen/Core>`，`#include <ceres/ceres.h>`

## 构建
- 目标平台：Windows，MSYS2 UCRT64（MinGW-w64 GCC 16.2），**C++17**
- 依赖：
  - `D:\Path\msys64\ucrt64` — Eigen 5.0.1、Ceres 2.2.0、glog 0.7.1、SuiteSparse 7.14.1
  - `D:\Path\sophus` — Sophus 1.24.6，头文件位于仓库根目录（`sophus/se3.hpp`）
  - `D:\Path\opencv` — OpenCV 4.14.0，MinGW 构建，启用 `OPENCV_ENABLE_NONFREE=ON` 以支持 SURF
- 消费者必须定义 `SOPHUS_USE_BASIC_LOGGING=1` 和 `GLOG_USE_GLOG_EXPORT=1`
- OpenCV 已从核心库移除；VO、小地图定位和标定目标按需链接
- 运行前需将 `D:\Path\msys64\ucrt64\bin` 与 `D:\Path\opencv\x64\mingw\bin` 加入 PATH

## 源代码结构
- `src/calibration/` — 摄像头标定（C++ / Python），`test.py` 含硬编码 Linux 路径
- `src/vo_frontend.cpp` + `include/slam/vo_frontend.h` — VO 前端（ORB 匹配 + 本质矩阵位姿估计）
- `src/ekf_slam.cpp` + `include/slam/ekf_slam.h` — 误差状态 EKF（Sophus/Eigen）
- `src/graph_slam.cpp` + `include/slam/graph_slam.h` — Ceres 因子图
- `include/slam/types.h` — 常用类型别名（SE3、Matrix6/12、MapObs、SE2）
- **小地图定位（cvAutoTrack 移植）**
  - `include/slam/capture.h` + `src/capture.cpp` — Capture 抽象层（VideoCapture + BitBlt 窗口客户区截屏，DPI 感知，标题精确/部分匹配，前台窗口模式）
  - `include/slam/minimap_pipeline.h` + `src/minimap_pipeline.cpp` — 小地图 ROI 裁剪（1920x1080 基准 MiniMapRect {59,15,218,218}）
  - `include/slam/map_store.h` + `src/map_store.cpp` — 大地图分块 SURF 特征缓存（output.png 12288²→3072² gray，分块+边界扩展+自研二进制缓存 file）
  - `include/slam/surf_loc.h` + `src/surf_loc.cpp` — SURF 小地图→大地图全局定位（BF + 逐轴线性尺度模型 + RANSAC 式剔除，误差 ~2px）
  - `include/slam/minimap_odom.h` + `src/minimap_odom.cpp` — 小地图帧间里程计（ORB 位移 + 极坐标相位相关测角）
  - `src/slam_main.cpp` — 全管线（视频/窗口输入 → 中央裁剪 VO → EKF 预测 → 小地图里程计/ SURF 定位 → Ceres 图优化 → 写回 EKF），支持 `--window` / `--foreground`
  - `src/capture_test.cpp` / `map_test.cpp` / `surf_test.cpp` / `cache_check.cpp` — 各模块验证
- `src/mock_test.cpp` / `graph_test.cpp` / `vo_test.cpp` — 后端与 VO 测试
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

## 约定
- SE(3)：右乘扰动；坐标系 Y-UP；小地图观测 `[x, z, yaw]`，yaw = atan2(R(0,2), R(2,2))
- 小地图帧间里程计用**世界系差分** `[Δx, Δz, Δyaw]`（与 T_mc 无关），yaw 差分需角度归一化
- 所有因子残差含 `sqrt_info` 白化（`evaluate` 用 info 二次型）
- 图优化使用 `SPARSE_NORMAL_CHOLESKY`；当前每帧一个节点，未启用边缘化
- `EKFSLAM::setState()` 用于图优化后写回，并重置帧间里程计参考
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

# 运行 VO 视频测试（需 OpenCV DLL）
. .\scripts\env.ps1
.\build\vo_test.exe [视频路径]

# 实时窗口定位（窗口化/无边框，不可最小化）
.\build\slam_main.exe --window "原神" --map "D:\maps\output.png" --fps 30
.\build\slam_main.exe --foreground --map "D:\maps\output.png"

# 小地图定位模块测试
.\build\capture_test.exe   # ROI 裁剪验证（视频）
.\build\capture_test.exe --window "原神" --frames 10  # 窗口截屏验证
.\build\map_test.exe       # 大地图特征缓存
.\build\surf_test.exe      # SURF 全局定位精度
.\build\slam_main.exe      # 全管线（视频驱动）
```

MSYS2 当前 `gnupg 2.4.9` 的 `gpg-agent` 在本机存在已知 IPC 问题，因此
`D:\Path\msys64\etc\pacman.conf` 暂时使用 `SigLevel = Never`。后续安装包时
需注意来源，待上游修复后恢复 `SigLevel = Required` 并重建 keyring。

## 已知问题
- 外参 `T_mc` 的 Y 平移在纯平面轨迹 + 小地图观测下不可观测；测试中靠先验约束（EKF 靠 Q 随机游走，图优化靠外参先验因子）
- `graph_slam::marginalize()` 仍未注入 Schur 补先验（滑动窗口未启用）
- `SurfLocator::locateNear()` 仍回退全局匹配（连续局部 ROI 匹配未实现；低纹理区域全局匹配会失败）
- `MinimapOdom` 的 yaw 用相位相关近似，`跟随视角`小地图设置下不可靠（cvAutoTrack 同样仅支持 `锁定方向`）
- BitBlt 仅能捕获可见的窗口化/无边框游戏；独占全屏、最小化窗口或被遮挡区域无法保证捕获

## 前置任务（来自 `todo.md`）
1. 摄像头标定（特征点检测 + subpix，交互式 UI）
2. 运行 SLAM（mask、视频、实时摄像头）
