# Dynamic Voxel Mapping

<p align="center">
  <strong>基于有限回波穿透的三维体素建图与动态残影清理 · 纯几何方法 · C++17</strong>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white" alt="C++17" />
  <img src="https://img.shields.io/badge/Deps-Eigen3%20%7C%20PCL-4B8BBE" alt="Eigen3 and PCL" />
  <img src="https://img.shields.io/badge/ROS-Not%20Required-008a80" alt="Zero ROS Dependency" />
  <img src="https://img.shields.io/badge/License-MIT-green.svg" alt="MIT License" />
</p>

行人和车辆在激光雷达建图过程中会留下多帧叠加的点云残影。本项目利用后续真实激光回波提供的自由空间证据，增量融合点云并清理曾被物体占据的历史体素。

核心算法从三维激光惯性 SLAM 工程的建图后端提取，独立编译只依赖 Eigen3 和 PCL。按时间顺序输入传感器系 XYZ 点云与对应的世界位姿，即可得到清障后的体素质心地图。[上游 SLAM 工程](https://github.com/hxfhxy/dynamic-lio-slam)

- 有限回波模式用邻域中实际测到的距离判断穿透，整个邻域缺测时保留历史观测。
- 自适应模式支持长期命中体素与近地体素的精确射线求交复验。
- 空间分块索引限制清障搜索范围，支持增量建图和回环优化后的地图重建。

[实车效果](#实车数据集效果) · [半静态封顶消融](#半静态停留与命中封顶消融) · [与 DUFOMap 对比](#与-dufomap-同输入定量对比) · [编译与使用](#编译与使用) · [算法原理](#算法原理) · [实验复现](#实验复现) · [已知局限](#已知局限)

## 实车数据集效果

以下对比使用 Velodyne VLP-32C 的实车扫描。图片展示有限回波基线，表格另列自适应模式的结果。[SJTU M2DGR 数据集](https://github.com/SJTU-ViSYS/M2DGR)

### 1. `gate_01` 校门口广场

<p align="center">
  <img src="assets/m2dgr_gate01_comparison.png" width="96%" alt="M2DGR gate_01 校门口清障前后的三维点云" />
</p>

两幅地图使用相同的 310 个关键帧和位姿，以 8 cm 体素重建，按高度着色。开启 `FiniteReturns` 后，约 20 m 长的车道残影带明显减少，两侧的石墩、路灯及灌木仍清晰可见。

图中标注的 **22,119** 是该区域地图点数的净减少量（204,213 → 182,094，约 10.8%）。这批数据缺少逐点动态标签，无法从点数变化确定实际清除了多少动态点。

### 2. `door_02` 建筑入口

<p align="center">
  <img src="assets/m2dgr_door02_doorway.png" width="96%" alt="M2DGR door_02 门口行人残影清理对比" />
</p>

上图比较两次完整 SLAM 回放。左图关闭源头动态过滤和后端清障，右图同时开启源头过滤和 `FiniteReturns`。全图疑似残影位置由 5,067 降至 590（减少 88.4%），门口 5.6 m 局部区域由 1,113 降至 69。该变化包含前后端的共同作用。

<p align="center">
  <img src="assets/m2dgr_door02_facade.png" width="96%" alt="M2DGR door_02 传统空射线与有限回波清障的静态结构对比" />
</p>

立面图比较历史空射线规则和有限回波规则。两次在线回放的重复观测结构覆盖率分别为 89.65% 和 97.75%。黄色高亮区域展示了立面与树冠附近的结构差异。

上图来自 2026-12-20 的回放。2026-12-21 使用相同设置再次运行有限回波模式，得到 869 个疑似残影位置和 97.66% 的重复观测结构覆盖率。源头检测和前端异步运行，每轮归档点云可能略有差异。

#### 固定输入的后端清障消融

为单独比较后端，四组都使用源头动态过滤开启时归档的同一批 146 个关键帧，固定点云和位姿，以 5 cm 体素重建。`Disabled` 这一行仅关闭后端清障。疑似残影与结构覆盖率由 252 帧原始扫描提供参考，分别衡量自由空间冲突和重复观测结构的保留程度。

| 后端清障模式 | 地图点数 | 疑似残影位置 ↓ | 重复观测结构覆盖率 ↑ | 持续观测结构覆盖率 ↑ |
|---|---:|---:|---:|---:|
| `Disabled` | 690,429 | 1,401 | 98.18% | 99.66% |
| `LegacyOpenSky` | 580,015 | 495 | 89.65% | 95.48% |
| `FiniteReturns` | 671,319 | 626 | 97.70% | 99.43% |
| `AdaptiveFiniteReturns` | 668,640 | 607 | 97.60% | 99.41% |

与历史空射线规则相比，有限回波基线的重复观测结构覆盖率提高约 8 个百分点。自适应模式在此基础上进一步减少 19 个疑似残影位置（3.04%），重复观测结构覆盖率仅变化 0.10 个百分点。

## 半静态停留与命中封顶消融

对于“先原地停留很久、后来才移走”的半静态物体，`FiniteReturns` 在累计命中 4 帧后会永久移出清障候选表；未封顶的 `AdaptiveFiniteReturns` 虽会继续复验，但若目标停留 50 帧，需累计 51 次精确穿透才能清除。

为在半静态清障速度与静态结构防误杀之间取得平衡，我们将**累计有效命中封顶（`clear_misses > min(keyframe_hits, cap)`，仅体素被再次命中占用时归零，激光束间隙不重置）**与**强制连续穿透（漏一帧即清零）**分开在受控测试和三组实车归档上做同输入消融：

| 策略 | 受控 50 帧无间隙（第几次删） | 受控 50 帧每 3 帧缺 1 束 | `door_02` 带前端残影 (`full_on`) | `door_02` 纯后端全图 / 门口 (`full_off`) | `door_02` 重复静态覆盖 | `gate_01` 车道悬空 / 地面保留 |
|---|---:|---:|---:|---:|---:|---:|
| `FiniteReturns`（命中 4 帧锁死） | 永不清除 | 永不清除 | 626 | 1,148 / 218 | 97.74% | 1,974 / 99.91% |
| `Adaptive`（无封顶） | 第 51 次 | 超窗口未清 | 607 | 1,045 / 146 | 97.66% | 1,559 / 99.90% |
| `Adaptive`（累计封顶 `cap=4`） | 第 5 次 | 第 5 次 | **604** | **1,019 / 122** | 97.66% | **1,348** / 99.88% |
| **`Adaptive`（累计封顶 `cap=5`，默认）** | **第 6 次** | **第 6 次** | **607** | **1,026 / 127** | **97.66%** | **1,372 / 99.89%** |
| 强制连续 5 帧（漏帧清零） | 第 5 次 | **永不清除** | 611 *(变差)* | 1,061 / 154 *(变差)* | 97.66% | 1,555 / 99.90% |
| 强制连续 6 帧（漏帧清零） | 第 6 次 | **永不清除** | 612 *(变差)* | 1,066 / 155 *(变差)* | 97.66% | 1,612 / 99.90% |

- **为何不采用强制连续**：32 线雷达垂直线束稀疏且关键帧按位移抽帧，目标移走后射线常隔 1～2 帧才打穿同一 5 cm 体素；漏帧清零在受控间隙测试下彻底失效，在 `door_02` 和 `gate_01` 上均出现明显退化。
- **为何默认 `cap=5`**：在静态 50 帧 + 偶发 3 次掠射 + 重命中测试中 100% 存活；在 `door_02` 上静态覆盖率仅变化 0.001%，纯后端门口残影由 146 降至 127；在 `gate_01` 上高处建筑/灯杆（`z > 2.2 m`）0 误删，同时近地擦边扰动比 `cap=4` 减少一半以上（475 vs 991 点）。

## 与 DUFOMap 同输入定量对比

使用完全相同的世界系点云与传感器位姿，在 M2DGR `door_02`（146 帧未过滤原始点云，466 万输入点）和 `gate_01`（310 帧，798 万输入点）上对比官方 C++ 版 [KTH-RPL/dufomap](https://github.com/KTH-RPL/dufomap)（RA-L 2024，离线双通 + TBB/OpenMP 多线程）与本项目（单线程在线单通，核心不足 400 行 C++17）。纯算法耗时均排除磁盘读写；因 DUFOMap 输出未降采样的原始点云，为公平起见同步报告 5 cm / 8 cm 体素化（`min_pts=2`）后的指标。

#### M2DGR `door_02`（146 帧未过滤纯后端，0.05 m 评估）

| 方法 | 运行模式 / 线程 | 全图残影 (降幅) | 门口残影 | 重复静态覆盖 | 持续静态覆盖 | 纯计算耗时 | 峰值内存 RSS |
|---|---|---:|---:|---:|---:|---:|---:|
| `Disabled`（关闭清障） | 在线单通 / 单线程 | 5,067 (0.0%) | 1,119 | 98.20% | 99.67% | 1.14 s | — |
| `FiniteReturns` (0.05 m) | 在线单通 / 单线程 | 1,148 (-77.3%) | 218 | 97.74% | 99.45% | 6.55 s | 191 MB |
| **`AdaptiveFiniteReturns` (`cap=5`, 0.05 m)** | **在线单通 / 单线程** | **1,026 (-79.8%)** | **127** | **97.66%** | **99.43%** | 8.07 s | **195 MB** |
| `DUFOMap` 官方默认 (0.10 m, 5 cm 体素化) | 离线双通 / TBB 多线程 | **517 (-89.8%)** *(原始 600)* | **22** *(原始 24)* | 96.19% *(原始 98.31%)* | 98.33% *(原始 99.06%)* | **2.03 s** | 462 MB |
| `DUFOMap` 同边长 (0.05 m, 5 cm 体素化) | 离线双通 / TBB 多线程 | 1,010 (-80.1%) *(原始 1,180)* | 162 *(原始 202)* | 97.63% *(原始 99.47%)* | 99.17% *(原始 99.72%)* | 4.57 s | 922 MB |

#### M2DGR `gate_01`（310 帧校门口广场，0.08 m 评估）

| 方法 | 运行模式 / 线程 | 广场点数 (已清) | 车道中段悬空残余 | 广场地面保留 | 纯计算耗时 | 峰值内存 RSS |
|---|---|---:|---:|---:|---:|---:|
| `Disabled`（关闭清障） | 在线单通 / 单线程 | 205,573 (0) | 10,778 | 100.00% | 1.67 s | — |
| **`AdaptiveFiniteReturns` (`cap=5`, 0.08 m)** | **在线单通 / 单线程** | 175,939 (-29,634) | **1,372** | **99.89%** | **6.19 s** | **162 MB** |
| `DUFOMap` 官方默认 (0.10 m, 8 cm 体素化) | 离线双通 / TBB 多线程 | 176,578 (-28,995) | 1,552 | 99.66% | 7.24 s | 640 MB |
| `DUFOMap` 同边长 (0.08 m, 8 cm 体素化) | 离线双通 / TBB 多线程 | 172,327 (-33,246) | 1,649 | 99.73% | 9.00 s | 796 MB |

**对比结论与定位取舍**：
- **同体素边长（0.05 m）下清障能力基本持平**：`door_02` 纯后端残影降幅为 **79.8% vs 80.1%**，门口残影为 **127 vs 162**；在 `gate_01` 稀疏 32 线广场上，本项目对 20 m 主车道残影清除更彻底，单线程耗时反而快于多线程 DUFOMap，峰值内存仅为 DUFOMap 的 **1/2.4～1/5**。
- **地面保护差异**：DUFOMap 默认 `0.10 m` 在门口慢速行人区清障更激进（`-89.8%`），但无地面保护，平地掠射角射线易在地面抠出空洞并削薄低矮灌木；收紧至 `0.05 m` 后地面恢复，清障率回落至与本项目接近。
- **DUFOMap 依然占优的边界**：离线双通可输出未体素化的原始点云密度，并能通过历史 `SEEN_FREE` 回溯剔除“先空后闯入”的末尾动态点；同时 DUFOMap 不依赖旋转雷达角度网格与地面高度估计，在固态雷达（Livox）、无人机及跨传感器泛化性上强于本项目。

## 编译与使用

### 环境

Ubuntu 下需要 C++17 编译器、CMake 3.16+、Eigen3、PCL（`pcl_common`）和 pkg-config。

```bash
sudo apt install git build-essential cmake libpcl-dev libeigen3-dev pkg-config

git clone https://github.com/hxfhxy/dynamic-voxel-mapping.git
cd dynamic-voxel-mapping
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
(cd build && ctest --output-on-failure)
```

### 可运行的 C++ 示例

假设雷达静止，初次扫描在 2 m 处看到一个障碍物。障碍移走后，同一方向的两次扫描都测到 4 m 处的背景。第一次穿透后旧体素仍在，第二次穿透后它被清除。下面的程序打印每次融合后的体素数，预期依次为 `50`、`51`、`50`。

```cpp
#include "dynamic_voxel_mapping/voxel_map.hpp"
#include <iostream>

using namespace dynamic_voxel_mapping;

int main()
{
  VoxelMap mapper({0.05, 2000000, ClearingMode::AdaptiveFiniteReturns});
  const Eigen::Isometry3d world_from_sensor = Eigen::Isometry3d::Identity();
  Cloud background;
  for (int i = -25; i < 25; ++i) {
    background.emplace_back(4.0f, i * 0.1f, 0.4f);
  }
  Cloud first = background;
  first[25] = pcl::PointXYZ(2.0f, 0.0f, 0.2f);

  for (const Cloud * scan : {&first, &background, &background}) {
    mapper.addScan(*scan, world_from_sensor);
    std::cout << mapper.size() << '\n';
  }
  auto map_cloud = mapper.centroids(2);
  return map_cloud->size() == 50 ? 0 : 1;
}
```

将代码保存为 `main.cpp`，与克隆得到的 `dynamic-voxel-mapping/` 目录同级。在同一位置新建以下 `CMakeLists.txt`。

```cmake
cmake_minimum_required(VERSION 3.16)
project(clearance_example LANGUAGES C CXX)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
add_subdirectory(dynamic-voxel-mapping)
add_executable(clearance_example main.cpp)
target_link_libraries(clearance_example PRIVATE dynamic_voxel_mapping)
```

在 `main.cpp` 所在目录编译运行。

```bash
cmake -S . -B build-example -DCMAKE_BUILD_TYPE=Release
cmake --build build-example --parallel
./build-example/clearance_example
```

接入真实里程计时，每帧传入传感器系的 `pcl::PointCloud<pcl::PointXYZ>` 和对应的 `world_from_sensor` 刚体变换。输入点需为有限坐标。若执行去畸变，点云和位姿应使用同一参考时刻。

`size()` 返回当前存储的体素数。`centroids(2)` 通常只输出累计至少两个点的体素质心，两个点可以来自同一帧。如果全部体素均低于阈值，接口会回退到输出全部质心。回环修正历史位姿后，创建新实例并按原顺序重放关键帧即可重建地图。[C++ 接口](include/dynamic_voxel_mapping/voxel_map.hpp)
## 算法原理

每次调用 `addScan` 都会融合当前扫描。从第二帧开始，若已开启清障且本帧至少有 50 个点，算法还会检查附近的历史体素。[核心实现](src/voxel_map.cpp)

1. 将点云按位姿投影至世界系，累计体素内的坐标和与点数。同一体素在一帧中被多个点命中时，`keyframe_hits` 只加一次。候选索引按边长约 5 m 的空间块维护。
2. 将当前帧投影到 **360 × 24 球面深度图**，每个角度格保留最近回波。方位角分辨率为 1°，俯仰网格中心覆盖 −16° 至 +15°。自适应模式另存实际射线的方向和距离。
3. 在传感器系内，筛选水平距离 1.2–6 m、高度低于 −0.15 m 的点。至少有 30 个样本时，取高度的第 5 百分位估计局部地面。基线和自适应模式分别保护地面以上 12 cm 和 5 cm 范围内的点。样本不足时保护世界系 Z 低于 6 cm 的体素。
4. 对本帧未命中、距离雷达 0.45–10 m 的历史体素，取同一俯仰格、方位角左右各一格范围内的最近距离 `r_min`。有限回波模式要求 `r_min` 有限，且比体素质心距离 `r_vox` 至少远 25 cm（严格判定为 `r_min > r_vox + 0.25 m`）。
5. 自适应模式对命中至少 4 帧或位于近地带的体素追加**射线与体素包围盒求交**。局部地面估计有效时，近地带为离地 5–12 cm。至少一条实测射线在回波终点前预留 25 cm 的线段内穿过体素，才计入穿透证据。
6. 每个通过判定的扫描使 `clear_misses` 加一。再次命中该体素时，`clear_misses` 归零（落在激光束间隙或未扫到时不重置）。`AdaptiveFiniteReturns` 对持久体素的有效命中次数设封顶 `kMaxPersistentHits = 5`（`effective_hits = min(keyframe_hits, 5)`），满足 `clear_misses >= 2 && clear_misses > effective_hits` 即删除体素——也就是说即使半静态目标原地停留 50 帧后才离开，离开后累计 6 次精确射线穿透即可清除，而静态目标因持续重命中清零不会误删。

### 清障模式

| 模式 | 穿透证据 | 稳态与地面策略 |
|---|---|---|
| `Disabled` | 仅融合点云 | 累计体素观测 |
| `LegacyOpenSky` | 有限回波及部分中高仰角无回波方向 | 4 帧命中后停止清障，12 cm 局部地面保护 |
| `FiniteReturns` | 有限回波 | 4 帧命中后停止清障，12 cm 局部地面保护 |
| `AdaptiveFiniteReturns`（默认） | 有限回波，持久/近地体素追加精确射线复验 | 稳态体素继续复验且有效命中封顶 5（累计 6 次精确穿透清除），5 cm 局部地面保护 |

[dynamic-lio-slam](https://github.com/hxfhxy/dynamic-lio-slam) 建图后端已同步默认启用本仓库的 `AdaptiveFiniteReturns` 模式。

## 实验复现

### 准备固定输入

在上游项目里将 `door_02` 转成 ROS 2 bag，再从上游仓库根目录执行以下命令。实验使用 M2DGR 公共参数、150 个 IMU 初始化样本和 5 cm 建图体素。[上游快速开始](https://github.com/hxfhxy/dynamic-lio-slam#快速开始)

```bash
./run_m2dgr.sh bags/door_02_ros2 frontend:=ieskf use_imu:=true deskew:=true \
  dynamic_filter:=true loop_closure:=true rate:=1.0 rviz:=false
```

播放结束后按一次 `Ctrl+C`，保留终端打印的归档目录。按编号顺序读取 `keyframes/<id>/cloud.pcd` 和 `pose.yaml`。使用 `translation` 和 `quaternion_xyzw` 构造世界位姿。构造 `Eigen::Quaterniond` 时参数顺序为 `w, x, y, z`。

分别选择四种 `ClearingMode`，每次创建新的 `VoxelMap`，体素边长设为 0.05 m，容量设为 5,000,000。用相同点云和位姿逐帧调用 `addScan`，最后取 `centroids(2)`。这样可比较同一归档在不同策略下的地图点数和局部残影。

### 评测方法

复算代理指标还需原始扫描、同步的雷达轨迹和回放时记录的 `/dynamic_points`。本仓库提供算法及单元测试，以下统计采用单独的离线分析流程。

从原始 bag 每隔 5 帧抽取一帧，在两次完整回放共有的时间范围内得到 252 帧。将轨迹刚体对齐后，使用两条轨迹的平均位姿投影原始扫描，为各组地图构造同一批参考位置。

- **疑似残影**按 10 cm 网格统计，选取距动态检测位置 18 cm 内的候选格。要求至少 3 次穿透，背景回波比目标位置远 35 cm 以上，穿透跨度至少 1 s，最后一次动态检测 0.5 s 后仍有穿透，且穿透次数多于近距离命中次数。共得到 5,136 个参考位置，统计其中 7.5 cm 内仍存在地图点的位置数。
- **结构覆盖率**取自雷达 1–8 m 范围内的 15 cm 网格，排除距动态检测位置 35 cm 内的区域。至少 4 帧观测且跨越 2 s 的参考位置有 67,276 个，其中至少 8 帧观测且跨越 5 s 的持续观测子集有 44,604 个。分别统计 15 cm 内仍存在地图点的参考位置占比。

## 仓库结构

```text
.
├── include/dynamic_voxel_mapping/voxel_map.hpp   # 体素建图与清障接口
├── src/voxel_map.cpp                           # 体素融合、深度图与射线求交
├── test/voxel_map_test.cpp                      # 清障、缺测保护和精确射线复验测试
├── assets/                                    # M2DGR 实车对比图
├── CMakeLists.txt
└── LICENSE
```

## 已知局限

- 目标移走后需要后续扫描提供充足的自由空间观测。目标后方缺少回波、超出清障范围或雷达未重访时，残影可能持续存在。
- 当前清障半径、深度图俯仰覆盖和地面保护阈值采用固定设置，其他雷达型号与安装高度需要重新评估适用性。
- 稀疏关键帧输入、角度离散、近距离遮挡和位姿误差都可能使有效穿透证据不足，或影响静态结构保留。
- 在 `door_02` 固定归档实验中，对自适应模式剩余的 607 个疑似残影位置查找最近地图点，去重后对应 596 个体素。其中 529 个在最后一次命中后只获得 0 或 1 次有效穿透，未达到清障阈值。

## 许可与致谢

代码采用 [MIT License](LICENSE)。感谢 [SJTU-ViSYS/M2DGR](https://github.com/SJTU-ViSYS/M2DGR) 提供实车数据。完整的传感器回放、前端里程计与后端建图流程见 [dynamic-lio-slam](https://github.com/hxfhxy/dynamic-lio-slam)。
