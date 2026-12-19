# Genshin SLAM

融合 SLAM 定位系统：结合 Genshin Impact 小地图数据与单目摄像头输入。

融合方式（方案 A）：小地图提供角色 2D 位姿 `(x, z, yaw)` 作为全局观测，与视觉里程计（VO）相对位姿融合，在线联合估计相机位姿 `T_cw ∈ SE(3)` 与相机-角色外参 `T_mc ∈ SE(3)`。

数学由 **Sophus**（SE(3) 类型）、**Eigen**（线性代数）、**Ceres 2.2**（图优化 LM + 自动求导）提供，核心 SLAM 代码不再依赖 OpenCV。

## 模块

| 模块 | 文件 | 说明 |
|------|------|------|
| SE(3) 类型 | `sophus` | `SE3d::exp/log/Adj`，右乘扰动，Y-UP |
| 误差状态 EKF | `src/ekf_slam.cpp` | 12 维误差状态，VO 驱动预测，小地图绝对观测 + 帧间里程计更新 |
| 图优化 SLAM | `src/graph_slam.cpp` | Ceres 因子图：VO + 小地图绝对观测 + 小地图帧间里程计 + 先验，`AutoDiffCostFunction` |
| EKF 测试 | `src/mock_test.cpp` | 圆形轨迹 + 噪声，200 帧 |
| 图优化测试 | `src/graph_test.cpp` | 同上，200 帧批量优化 |
| 推导文档 | `docs/derivation.md` | EKF + 图优化完整公式推导 |

## 在线运行流程

`slam_main` 当前按帧执行以下融合流程：

1. 从游戏画面中央裁剪出 VO 输入（避开小地图与大部分 HUD）；
2. ORB 视觉里程计给出相机相对旋转（默认不使用无尺度平移）；
3. EKF 用 VO 做预测，小地图帧间里程计做高频更新；
4. 每 10 帧做一次 SURF 大地图全局定位，校正 `(x, z)`；
5. 图优化每 30 帧运行一次，联合优化相机位姿、外参 `T_mc`、VO 与两种小地图因子；
6. 图优化结果写回 EKF，继续下一帧。

未提供 VO 尺度时（默认 `--vo-scale 0`），VO 只约束旋转；平移由小地图里程计和 SURF 定位提供。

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
.\build\mock_test.exe     # EKF
.\build\graph_test.exe    # 图优化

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
| Character ATE | 0.25 m | **0.12 m** |
| 外参平移误差 | **0.07 m** | 0.08 m |
| 外参旋转误差 | 1.07 deg | 3.96 deg |

小地图帧间里程计将 EKF 的 Camera ATE 从 0.51m（仅绝对观测）降到 0.24m，图优化从 0.19m 降到 0.13m：它提供与 VO 独立的高频相对约束，显著抑制帧间漂移。

图优化因联合重线性化位姿更准；EKF 顺序处理、内存 O(1)，二者在观测足够时均可收敛。

## 已知问题

- **外参 `T_mc` 的 Y 平移不可观测**：纯平面运动 + `(x,z,yaw)` 小地图观测下，垂直方向无约束。图优化需外参先验因子，EKF 需 Q 随机游走保持可辨识。
- `graph_slam::marginalize()` 尚未注入 Schur 补先验（滑动窗口模式未启用）。
- `slam_main` 每帧新增一个图节点，长时间运行内存和求解时间会持续增长；当前适合短时验证，尚未启用滑动窗口/边缘化。
- VO 的平移没有公制尺度；未标定 `--vo-scale` 时默认只融合旋转，避免尺度污染。
- 小地图帧间里程计的 yaw 仍为相位相关近似，建议使用“锁定方向”小地图。
- `docs/derivation.md` 中 EKF 的 `updateDelayed()` 延迟处理仍为简化实现。

## 下一步（见 `todo.md`）

1. 摄像头标定（特征点检测 + subpix，交互式 UI）
2. 运行 SLAM（mask、视频、实时摄像头）
