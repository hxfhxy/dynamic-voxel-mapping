# Dynamic Voxel Mapping

<p align="center">
  <strong>纯几何 3D 激光雷达建图动态残影清理算法 · 有限回波穿透（Finite Returns）· 零深度学习 · 零 ROS 依赖</strong>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white" alt="C++17" />
  <img src="https://img.shields.io/badge/Deps-Eigen3%20%7C%20PCL-4B8BBE" alt="Eigen3 and PCL" />
  <img src="https://img.shields.io/badge/ROS-Not%20Required-008a80" alt="Zero ROS Dependency" />
  <img src="https://img.shields.io/badge/License-MIT-green.svg" alt="MIT License" />
</p>

本项目是从三维激光惯性 SLAM 工程 [dynamic-lio-slam](https://github.com/hxfhxy/dynamic-lio-slam) 后端独立提取出来的**三维体素建图与在线动态去重影算法分享仓**。

核心思想非常直接：**「未知空间 ≠ 自由空间」**。只依靠真实测到、且位于历史体素后方的**有限回波（Finite Returns）**作为穿透证据来擦除动态鬼影；对于激光缺测、超量程或朝向天空的无回波方向，一律保留历史静态观测，避免误删高处标牌、树冠和建筑立面。同时在改进模式（`AdaptiveFiniteReturns`）中引入**精确射线-体素盒求交**，在不增加误删的前提下继续清理停留较久或靠近地面的动态残留。

---

## 实车数据集效果（SJTU M2DGR · Velodyne VLP-32C）

### 1. M2DGR `gate_01` 校门口广场：20 米动态残影带清除

<p align="center">
  <img src="assets/m2dgr_gate01_comparison.png" width="96%" alt="M2DGR gate_01 校门口实车动态残影对比" />
</p>

同一批 310 帧真实 32 线雷达扫描与位姿（8 cm 体素，纯原始高程着色、无人工伪色）：行驶车辆与行人穿过车道在左图留下一整条 20 米长的实体鬼影带，开启有限回波清障后校门口区域共清除 **22,119** 个动态残影点，两侧 12 个石墩、路灯柱和灌木完整保留。

### 2. M2DGR `door_02` 建筑入口：行人去重影 & 静态立面防误删

<p align="center">
  <img src="assets/m2dgr_door02_doorway.png" width="96%" alt="M2DGR door_02 门口行人动态残影对比" />
</p>

<p align="center">
  <img src="assets/m2dgr_door02_facade.png" width="96%" alt="M2DGR door_02 建筑立面与树冠防误删对比" />
</p>

在 M2DGR `door_02`（146 个关键帧、5 cm 体素）固定同一组归档点云与位姿，对照基于原始激光扫描构造的代理指标：

| 清障策略 | 疑似动态残影位置 | 重复观测静态覆盖率 | 持续观测静态覆盖率 | 说明 |
|---|---:|---:|---:|---|
| 关闭清障（原始累积） | 5,067 | 98.20% | 99.67% | 门口行人留下密集悬浮残影 |
| 原空射线规则（`LegacyOpenSky`） | 495 | 89.65% | 95.48% | 缺测被当自由空间，立面与树冠误删明显 |
| 有限回波基线（`FiniteReturns`） | 626 | 97.70% | 99.43% | 仅用有限回波穿透，覆盖率恢复 +8.05% |
| **改进有限回波（`AdaptiveFiniteReturns`）** | **607** | **97.60%** | **99.41%** | 重验稳态与近地体素，残影进一步下降 |

> 注：M2DGR 数据集无逐点语义动态标签，上表为基于 252 帧原始未过滤激光扫描统计的自由空间穿透冲突与重复观测覆盖代理指标；在完整实车在线闭环接入中，有限回波将全图残影位置从 `5,067` 压至 `590`（**-88.4%**），门口 5.6 m 局部冲突格从 `1,113` 降至 `69`。

---

## 算法原理

1. **体素增量融合**：按已知位姿 `world_from_sensor` 将当前帧点云投影至世界系，按固定体素边长累加质心与命中关键帧数 `keyframe_hits`，同时按 5 m 空间瓦片维护候选索引，避免每次扫描遍历全图。
2. **构建球面深度图**：将当前扫描栅格化为 `360 × 24`（水平 1°、俯仰 `−16° ~ +15°`）的球面最小深度图；开启 `AdaptiveFiniteReturns` 时同时保留每个网格内的精确归一化射线方向与距离。
3. **坡道局部地面保护**：在传感器系近场（水平距离 `1.2 ~ 6.0 m`）取高度 P5 分位估计局部地面，避免坡道场景啃掉地面点；硬保护裕度在基线模式为 `12 cm`，自适应模式收紧至 `5 cm`。
4. **有限回波穿透判定**：在 `0.45 ~ 10.0 m` 范围内检查邻近历史体素，在方位角 `±1` 邻域取最小测距 `r_min`。仅当存在**真实有限回波**满足 `r_min > r_vox + 0.25 m` 时，才累计一次穿透证据 `clear_misses`。
5. **稳态与近地体素精确射线复验（`AdaptiveFiniteReturns`）**：对于命中 ≥ 4 帧的稳态体素及 `5 ~ 12 cm` 近地体素，要求邻域内至少存在一条真实有限回波射线线段与该体素的世界坐标 AABB 实际相交（`crossesVoxel`），防止相邻光束误伤静态边缘。
6. **迟滞删除与未知空间保护**：满足 `clear_misses >= 2 && clear_misses > keyframe_hits` 才删除体素；无回波方向（深度格为 `∞`）不提供任何清障证据，完整保留缺测区域的静态结构。

### 四种清障模式说明

| 模式 | 对无回波方向的处理 | 稳态/近地体素策略 |
|---|---|---|
| `Disabled` | 不做清障 | 仅累加体素 |
| `LegacyOpenSky` | 中高仰角无回波允许清障（历史对照） | 4 帧命中后永久保护，12 cm 地面保护 |
| `FiniteReturns` | 仅真实有限回波可清障 | 4 帧命中后永久保护，12 cm 地面保护 |
| `AdaptiveFiniteReturns`（默认） | 仅真实有限回波可清障 | 4 帧稳态与 5–12 cm 近地体素走精确射线求交复验 |

---

## 编译、测试与最小 C++ 示例

Ubuntu 依赖仅需 C++17 编译器、CMake、Eigen3、PCL（`pcl_common`）与 pkg-config，无需安装 ROS：

```bash
sudo apt install build-essential cmake libpcl-dev libeigen3-dev pkg-config
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

核心算法仅包含 `include/dynamic_voxel_mapping/voxel_map.hpp` 与 `src/voxel_map.cpp` 两个文件，可直接接入已有激光里程计或 SLAM 建图后端：

```cpp
#include "dynamic_voxel_mapping/voxel_map.hpp"

using namespace dynamic_voxel_mapping;

VoxelMap mapper({0.05, 2000000, ClearingMode::AdaptiveFiniteReturns});
// 按时间顺序输入传感器系点云（pcl::PointCloud<pcl::PointXYZ>）与世界位姿（Eigen::Isometry3d）
mapper.addScan(sensor_cloud, world_from_sensor);
// 输出至少命中 2 个观测点的体素质心地图（自动抑制单次孤立飞点）
auto map_cloud = mapper.centroids(2);
```

> 若后端发生回环优化修改历史位姿，新建 `VoxelMap` 实例并按优化后的位姿顺序重放归档关键帧即可重建一致地图；完整实车 M2DGR / KITTI 回放与前后端联动见 [dynamic-lio-slam](https://github.com/hxfhxy/dynamic-lio-slam)。

---

## 仓库结构

```text
.
├── include/dynamic_voxel_mapping/voxel_map.hpp   # 核心体素建图与清障接口
├── src/voxel_map.cpp                             # 球面深度图、有限回波穿透与精确射线求交实现
├── test/voxel_map_test.cpp                       # 缺测保真、有限回波清障与稳态/近地复验单测
├── assets/                                       # M2DGR 实车数据集对比图
├── CMakeLists.txt
└── LICENSE
```

---

## 已知局限与边界

在真实雷达数据中，以下情形仍可能保留少量动态残留点：

1. 动态目标后方无有效背景回波（如朝向开阔天空或超出雷达有效量程）；
2. 目标移动轨迹超出默认 `10 m` 清障半径或位于 `−16° ~ +15°` 俯仰视场外；
3. 紧贴地面的脚踝/轮胎点落入 `5 cm` 硬保护带内，或前端里程计本身存在明显位姿抖动；
4. 目标离开后雷达未再从该方向扫过，缺乏后续穿透观测证据。

若在在线 SLAM 场景下追求更低残留并同时保护前端配准，建议结合单帧自由空间动静分离（详见完整工程 [dynamic-lio-slam](https://github.com/hxfhxy/dynamic-lio-slam)）。

---

## 致谢与协议

- 上游完整 SLAM 系统：[dynamic-lio-slam](https://github.com/hxfhxy/dynamic-lio-slam)
- 实车验证数据集：[SJTU-ViSYS/M2DGR](https://github.com/SJTU-ViSYS/M2DGR)
- 本仓库采用 **MIT License**，详见 [LICENSE](LICENSE)。
