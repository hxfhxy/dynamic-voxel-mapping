# Dynamic Voxel Mapping

Dynamic Voxel Mapping 是一个轻量、零 ROS 依赖的 C++17 纯几何三维体素建图与动态残影清理库，从上游激光-惯性 SLAM 工程 [dynamic-lio-slam](https://github.com/hxfhxy/dynamic-lio-slam) 的建图后端提取。只依赖 `Eigen3` 与 `PCL (pcl_common)`，按时间顺序输入传感器系点云与世界位姿，即可利用后续真实激光回波提供的自由空间证据在线剔除行人、车辆及半静态物体的历史残影，并保留静态立面与真实地面。

| 模块 / 文件 | 角色 |
|---|---|
| `include/dynamic_voxel_mapping/voxel_map.hpp` | 对外接口：`ClearingMode`、`Options`、`PreparedScan` 与 `VoxelMap` 主类 |
| `include/dynamic_voxel_mapping/measured_points.hpp` | 可选的实测点降采样，保留最靠近体素质心的输入点 |
| `src/voxel_map.cpp` | 核心实现：点云体素融合、5 m 空间分块索引、360×24 球面深度图、局部地面估计与射线-AABB 穿透判定 |
| `test/voxel_map_test.cpp` | 单元测试：缺测空间保留、有限回波清除、持久体素复验、50 帧半静态封顶清除及近地保护 |

## 算法架构

```text
输入：(sensor_cloud, world_from_sensor)
    |
    +---> prepare()   : 校验 SE(3) 位姿与点云有限性，预聚合增量体素并检查容量上限
    |
    +---> integrate() : 写入体素重心与累计命中 keyframe_hits（再次命中清零 clear_misses）
    |                   新体素注册到 5 m 空间分块 candidates 索引表
    |
    v  （当 clearing != Disabled 且 scan_count > 0、点数 >= 50 时触发局部复验）
    +---> 传感器系局部观测构建
    |       |-- 360 x 24 球面深度图 range_img（1° 方位角 x [-16°, +15°] 俯仰，存最近距离）
    |       |-- AdaptiveFiniteReturns 额外按角度格缓存实际射线方向与长度 rays
    |       +-- 取 r_xy in [1.2, 6.0] m, z < -0.15 m（>=30 点）第 5 百分位估计局部地面
    |
    v
    +---> 传感器周围 10 m 空间块候选体素筛选（seenThrough）
    |       |-- 剔除局部地面保护带下方体素（自适应模式留 5 cm，基线留 12 cm）
    |       |-- 球面邻域查表初筛：r_min > r_vox + 0.25 m（整个邻域无回波则跳过保护）
    |       |-- 若为持久体素（hits >= 4）或近地体素：
    |       |     AdaptiveFiniteReturns 检查射线是否穿过内缩的体素 AABB，忽略擦边或单点相切
    |       +-- 穿透计数 clear_misses++（激光束间隙漏扫不重置），计算 effective_hits = min(hits, 5)
    |             满足 clear_misses >= 2 && clear_misses > effective_hits 即删除体素
    |
    v
输出：centroids(min_points)  （按累计点数过滤稀疏飞点，返回去重影全局地图）
```

### 清障模式

| 模式 | 自由空间穿透证据 | 稳态命中与地面保护策略 |
|---|---|---|
| `Disabled` | 关闭清障，仅做体素质心融合 | 永久保留全部体素 |
| `LegacyOpenSky` | 有限回波穿透 + 部分中高仰角无回波空射线 | `keyframe_hits >= 4` 后停止复验，12 cm 局部地面保护 |
| `FiniteReturns` | 仅有限回波（要求同一/相邻扇区有更远实测回波） | `keyframe_hits >= 4` 后停止复验，12 cm 局部地面保护 |
| `AdaptiveFiniteReturns`（默认） | 有限回波初筛 + 持久/近地体素追加**精确射线-AABB 相交**复验 | 稳态体素持续复验且**有效命中封顶 `kMaxPersistentHits = 5`**，5 cm 局部地面保护 |

> **默认使用 `AdaptiveFiniteReturns (cap=5)` 的原因**
> 1. 传统 `FiniteReturns` 在命中 4 帧后直接锁定体素，导致“短暂驻留后离开”的半静态车辆/行人永久残留；而不封顶模式下停留 50 帧后需要 51 次穿透才能清理。
> 2. 设 `effective_hits = min(keyframe_hits, 5)` 且仅在**体素再次被点云命中占用时才把 `clear_misses` 归零**（落在雷达线束间隙时保留累计进度）：命中至少 5 帧的体素，若后续没有再次命中，累计 **6 个关键帧的有效穿透** 就会清除。多个回波在同一帧内只计一次。遮挡、漏扫、位姿误差和点云稀疏程度都会影响实际结果。

## 依赖

- C++17 编译器（GCC / Clang）
- CMake >= 3.16
- Eigen3
- PCL（仅使用 `pcl_common`，不拉起 VTK / MPI GUI 依赖）
- pkg-config

```bash
sudo apt update
sudo apt install -y git build-essential cmake libpcl-dev libeigen3-dev pkg-config
```

## 构建与测试

```bash
git clone https://github.com/hxfhxy/dynamic-voxel-mapping.git
cd dynamic-voxel-mapping
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
(cd build && ctest --output-on-failure)
```

## 接入与使用

### 方式一：CMake 子目录集成与最小可运行示例

在传感器位置不动、目标位于 `2 m` 随后离开暴露出 `4 m` 背景的受控场景中，首次穿透（`clear_misses = 1`）保留旧体素，第二次穿透（`clear_misses = 2 > 1`）清除动态体素；三次调用后的体素总数输出依次为 `50`、`51`、`50`：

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

配套 `CMakeLists.txt` 与编译运行命令：

```cmake
cmake_minimum_required(VERSION 3.16)
project(clearance_example LANGUAGES C CXX)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
add_subdirectory(dynamic-voxel-mapping)
add_executable(clearance_example main.cpp)
target_link_libraries(clearance_example PRIVATE dynamic_voxel_mapping)
```

```bash
cmake -S . -B build-example -DCMAKE_BUILD_TYPE=Release
cmake --build build-example --parallel
./build-example/clearance_example
```

### 方式二：接入实车 SLAM 与回环后地图重建

直接使用雷达实测点即可。需要降采样时，可在调用 `addScan` 前选取每个体素内最靠近质心的实测点。只依赖头文件，`sensor_cloud` 是同一参考时刻的传感器系输入点云。

```cpp
#include "dynamic_voxel_mapping/measured_points.hpp"

void update(dynamic_voxel_mapping::VoxelMap& mapper,
            const dynamic_voxel_mapping::Cloud& sensor_cloud,
            const Eigen::Isometry3d& world_from_sensor)
{
  auto samples = dynamic_voxel_mapping::measuredVoxelSample(sensor_cloud, 0.05);
  mapper.addScan(*samples, world_from_sensor);
}
```

**输入要保留原始回波的位置。** 两束绕开障碍的激光，其平均坐标可能落在穿过障碍的方向上。`addScan` 无法识别上游已经合成的质心，`measuredVoxelSample` 也不能恢复旧归档丢失的回波。只在清障输入前使用这个采样器，配准和输出地图可以继续使用质心。

- **输入约束**：按时间顺序逐帧调用 `addScan(cloud, world_from_sensor)`，传入传感器系有限坐标 `pcl::PointXYZ` 点云与对应世界位姿（`world_from_sensor` 必须正交、行列式近 1）。若前端已执行运动去畸变，点云和位姿须对齐到同一参考时刻。
- **零失败队列预检（`prepare` + `integrate`）**：多线程关键帧归档可在写入磁盘前先调用 `prepare()` 检查非法坐标/位姿或体素容量上限（溢出抛出 `std::runtime_error`），确认无误后再执行 `integrate()` 避免半途状态损坏。
- **输出与回环重建**：`centroids(min_points)` 输出累计命中点数不少于阈值的体素质心（若全部体素均低于阈值会自动回退输出全量质心，保证首帧不为空）；后端回环优化历史位姿后，新建 `VoxelMap` 实例按原时间顺序重放关键帧即可按新位姿重建并重新评估穿透证据。

## 配置与接口参数

### 初始化选项（`dynamic_voxel_mapping::Options`）

| 字段 | 默认值 | 说明 |
|---|---|---|
| `voxel_leaf` | `0.10` | 全局三维体素网格边长（m），实车推荐 `0.05 ~ 0.15` |
| `max_voxels` | `2000000` | 全局最大体素容量上限，超出在 `prepare()` 阶段抛出异常 |
| `clearing` | `ClearingMode::AdaptiveFiniteReturns` | 清障模式（`Disabled` / `FiniteReturns` / `LegacyOpenSky` / `AdaptiveFiniteReturns`） |

### 公开接口（`VoxelMap`）

| 方法 | 说明 |
|---|---|
| `VoxelMap(Options options = {})` | 构造体素地图实例（禁止拷贝，支持移动） |
| `prepare(cloud, pose)` | 只读预检点云、位姿合法性与容量余量，返回增量 `PreparedScan` |
| `integrate(cloud, pose, prepared)` | 提交已预检扫描并在传感器附近区域执行动态体素清理 |
| `addScan(cloud, pose)` | `prepare` + `integrate` 的便捷单步接口 |
| `centroids(min_points = 1)` | 导出累计点数 `>= min_points` 的全局体素质心点云 |
| `size()` / `scanCount()` / `options()` | 查询当前活跃体素数量、已融合扫描帧数与只读配置 |

### 核心内部几何参数（`src/voxel_map.cpp`）

| 参数常量 | 数值 | 说明 |
|---|---|---|
| 球面深度图分辨率 `kNumAz × kNumEl` | `360 × 24` | 方位角 `1°` 分辨率，俯仰角覆盖 `−16° ~ +15°`（匹配典型 32 线机械雷达） |
| 清障有效半径 `kClearMinRange` ~ `kClearMaxRange` | `0.45 ~ 10.0 m` | 候选检索块边长 `5 m`，限制清理计算范围在有效密扫区 |
| 穿透安全余量 `kVisibilityMargin` | `0.25 m` | 邻域最近回波要比候选体素的点云质心远 0.25 m。精确复验用截止到回波前 0.25 m 的线段 |
| 地面保护高度 `kAdaptiveGroundMargin` / `kGroundMargin` | `0.05 m` / `0.12 m` | 基于样本第 5 百分位估计局部地面；样本 `< 30` 时回退保护世界 `Z < 0.06 m` |
| 持久或近地体素的 AABB 内缩宽度 | `0.02 × voxel_leaf` | 每个面向内收缩，5 cm 体素对应 1 mm。线段与内部需有正长度的交集 |
| 持久命中封顶 `kMaxPersistentHits` | `5` | 稳态体素最多按 `5` 次命中计穿透门槛，累计 6 次精确射线穿透即清理 |

## 当前版本回归测试

`ctest` 包含先占用 50 帧、再分别输入不同射线的用例。5 cm 体素中，目标从两束激光之间露出时，选取原始点可避免虚构穿透。以下结果只对应持久体素的受控几何条件。

| 后续观测 | 结果 |
|---|---|
| 两束均绕开目标，使用原始点或 `measuredVoxelSample` | 保留 |
| 射线沿体素表面或在约 0.5 mm 处擦过 | 保留 |
| 射线穿过体素中心，后方有足够远的有效回波 | 在第 6 个有效关键帧清除 |

### 固定输入复测

![同一批关键帧下的清障效果与行人区域残影](assets/clearance_comparison.png)

使用上游修复后生成的 `door_02` 归档，固定 143 个关键帧、4,540,147 个输入点及其位姿。体素为 5 cm，导出阈值为 2。仅切换 `voxel_map.cpp` 的求交规则，旧版（`246a36c`）导出 662,626 点，新版导出 662,783 点。新增 157 个体素中，96 个在至少 4 个关键帧里有距离 5 cm 以内的回波。这个统计反映重复观测，缺少逐点动静标签，无法断言新增的点全是静态结构。

相同方法复测合成场景的 58 个关键帧，行人经过区域残留点均为 1,322 个。新规则在擦边场景下减少误删，对这组数据的残影数量没有改善。

## 历史实车验证与消融对比

下方实车图表与耗时记录来自加入实测点采样和内缩边界之前的版本（见 `7cf4c40`）。使用新版本复现时应注明输入点云的采样方式和关键帧数量。

以下测试基于 [SJTU-ViSYS/M2DGR](https://github.com/SJTU-ViSYS/M2DGR) 的 Velodyne VLP-32C 实车扫描，上游 [dynamic-lio-slam](https://github.com/hxfhxy/dynamic-lio-slam) 已默认启用 `AdaptiveFiniteReturns`。

### 1. M2DGR 实车视觉与局部对比

#### `gate_01` 校门口广场（固定 310 个关键帧与位姿，0.08 m 体素重建）

<p align="center">
  <img src="assets/m2dgr_gate01_comparison.png" width="96%" alt="M2DGR gate_01 校门口清障前后的三维点云" />
</p>

开启有限回波清障后，约 20 m 车道动态残影带显著清除（区域净减少 22,119 点，`204,213 -> 182,094`），两侧石墩、路灯及灌木完整保留。

#### `door_02` 建筑入口（在线完整回放与立面静物保留）

<p align="center">
  <img src="assets/m2dgr_door02_doorway.png" width="96%" alt="M2DGR door_02 门口行人残影清理对比" />
</p>

<p align="center">
  <img src="assets/m2dgr_door02_facade.png" width="96%" alt="M2DGR door_02 传统空射线与有限回波清障的静态结构对比" />
</p>

- 上图全系统对比：同时开启源头过滤与后端有限回波清障后，全图疑似残影位置由 `5,067` 降至 `590`（降幅 `88.4%`），门口 `5.6 m` 区域由 `1,113` 降至 `69`。
- 立面细节对比：与传统允许空射线直接清空的规则相比，重复观测静态结构覆盖率由 `89.65%` 提升至 `97.75%`。

### 2. 固定输入四模式消融（`door_02` 同批 146 关键帧，0.05 m 体素）

| 后端清障模式 | 地图点数 | 疑似残影位置 ↓ | 重复观测静态覆盖 ↑ | 持续观测静态覆盖 ↑ |
|---|---:|---:|---:|---:|
| `Disabled` | 690,429 | 1,401 | 98.18% | 99.66% |
| `LegacyOpenSky` | 580,015 | 495 | 89.65% | 95.48% |
| `FiniteReturns` | 671,319 | 626 | 97.70% | 99.43% |
| **`AdaptiveFiniteReturns`** | **668,640** | **607** | **97.60%** | **99.41%** |

### 3. 半静态停留与命中封顶消融（50 帧滞留场景）

| 策略 | 受控 50 帧无间隙（第几次删） | 受控 50 帧每 3 帧缺 1 束 | `door_02` 带前端残影 | `door_02` 纯后端全图 / 门口 | `door_02` 静态覆盖 | `gate_01` 车道悬空 / 地面保留 |
|---|---:|---:|---:|---:|---:|---:|
| `FiniteReturns`（4 帧锁死） | 永不清除 | 永不清除 | 626 | 1,148 / 218 | 97.74% | 1,974 / 99.91% |
| `Adaptive`（无封顶） | 第 51 次 | 超窗口未清 | 607 | 1,045 / 146 | 97.66% | 1,559 / 99.90% |
| `Adaptive`（累计封顶 `cap=4`） | 第 5 次 | 第 5 次 | **604** | **1,019 / 122** | 97.66% | **1,348** / 99.88% |
| **`Adaptive`（累计封顶 `cap=5`，默认）** | **第 6 次** | **第 6 次** | **607** | **1,026 / 127** | **97.66%** | **1,372 / 99.89%** |
| 强制连续 5 帧（漏帧清零） | 第 5 次 | **永不清除** | 611 | 1,061 / 154 | 97.66% | 1,555 / 99.90% |
| 强制连续 6 帧（漏帧清零） | 第 6 次 | **永不清除** | 612 | 1,066 / 155 | 97.66% | 1,612 / 99.90% |

### 4. 与 DUFOMap 同输入定量对比

使用完全相同的世界系点云和位姿，对比官方 C++ 版 [KTH-RPL/dufomap](https://github.com/KTH-RPL/dufomap)（RA-L 2024，离线双通 + TBB/OpenMP 多线程）与本项目（单线程在线单通），纯算法耗时均排除磁盘读写：

#### `door_02`（146 帧未过滤点云 / 466 万输入点，0.05 m 评估）

| 方法 | 运行模式 / 线程 | 全图残影 (降幅) | 门口残影 | 重复静态覆盖 | 持续静态覆盖 | 纯计算耗时 | 峰值内存 RSS |
|---|---|---:|---:|---:|---:|---:|---:|
| `Disabled` | 在线单通 / 单线程 | 5,067 (0.0%) | 1,119 | 98.20% | 99.67% | 1.14 s | — |
| `FiniteReturns` (0.05 m) | 在线单通 / 单线程 | 1,148 (-77.3%) | 218 | 97.74% | 99.45% | 6.55 s | 191 MB |
| **`AdaptiveFiniteReturns` (`cap=5`, 0.05 m)** | **在线单通 / 单线程** | **1,026 (-79.8%)** | **127** | **97.66%** | **99.43%** | 8.07 s | **195 MB** |
| `DUFOMap` 默认 (0.10 m, 5 cm 体素化) | 离线双通 / TBB 多线程 | **517 (-89.8%)** *(原始 600)* | **22** *(原始 24)* | 96.19% *(原始 98.31%)* | 98.33% *(原始 99.06%)* | **2.03 s** | 462 MB |
| `DUFOMap` 同边长 (0.05 m, 5 cm 体素化) | 离线双通 / TBB 多线程 | 1,010 (-80.1%) *(原始 1,180)* | 162 *(原始 202)* | 97.63% *(原始 99.47%)* | 99.17% *(原始 99.72%)* | 4.57 s | 922 MB |

#### `gate_01`（310 帧广场 / 798 万输入点，0.08 m 评估）

| 方法 | 运行模式 / 线程 | 广场点数 (已清) | 车道中段悬空残余 | 广场地面保留 | 纯计算耗时 | 峰值内存 RSS |
|---|---|---:|---:|---:|---:|---:|
| `Disabled` | 在线单通 / 单线程 | 205,573 (0) | 10,778 | 100.00% | 1.67 s | — |
| **`AdaptiveFiniteReturns` (`cap=5`, 0.08 m)** | **在线单通 / 单线程** | 175,939 (-29,634) | **1,372** | **99.89%** | **6.19 s** | **162 MB** |
| `DUFOMap` 默认 (0.10 m, 8 cm 体素化) | 离线双通 / TBB 多线程 | 176,578 (-28,995) | 1,552 | 99.66% | 7.24 s | 640 MB |
| `DUFOMap` 同边长 (0.08 m, 8 cm 体素化) | 离线双通 / TBB 多线程 | 172,327 (-33,246) | 1,649 | 99.73% | 9.00 s | 796 MB |

> 这次 `door_02` 测试中，同为 0.05 m 体素时，两个方法的疑似残影降幅为 `79.8%` 和 `80.1%`，峰值内存为 `195 MB` 和 `922 MB`。运行线程数和处理方式不同，耗时仅供这组输入参考。

## 实验复现说明

1. 在上游仓库生成含关键帧的归档目录：
   ```bash
   ./run_m2dgr.sh bags/door_02_ros2 deskew:=true \
     dynamic_filter:=true loop_closure:=true rate:=1.0 rviz:=false
   ```
2. 播放结束后按一次 `Ctrl+C` 保存归档，按序读取 `keyframes/<id>/cloud.pcd` 与 `pose.yaml`（注意 `Eigen::Quaterniond` 构造顺序为 `w, x, y, z`，而 `pose.yaml` 字段为 `quaternion_xyzw`）。
3. 分别用不同 `ClearingMode` 创建 `VoxelMap({0.05, 5000000, mode})`，逐帧传入 `addScan`，最后调用 `centroids(2)` 导出体素质心对比。离线代理指标通过从原始 bag 每 5 帧抽取的 252 帧对齐参考位置统计 free-space 穿透冲突（5,136 个疑似位置）与重复/持续静态结构保留（67,276 / 44,604 个网格）。

## 项目结构

```text
dynamic-voxel-mapping/
├── include/
│   └── dynamic_voxel_mapping/
│       ├── measured_points.hpp   # 实测点降采样
│       └── voxel_map.hpp         # VoxelMap / Options / ClearingMode 接口
├── src/
│   └── voxel_map.cpp             # 体素融合、空间分块、深度图与射线求交
├── test/
│   └── voxel_map_test.cpp        # 离线单元测试
├── assets/
│   ├── clearance_comparison.png
│   ├── m2dgr_gate01_comparison.png
│   ├── m2dgr_door02_doorway.png
│   └── m2dgr_door02_facade.png
├── CMakeLists.txt
└── LICENSE
```

## 已知限制

- 仅依赖后续有限回波作为证据：如果动态目标离开后背后无有效背景回波、超出 `10 m` 清障半径或传感轨迹再未经过该区域，历史残影仍会保留（实测 `door_02` 残余的 596 个疑似体素中有 529 个仅获得 0 或 1 次穿透）。
- 深度图俯仰网格（`−16° ~ +15°`）与局部地面采样区间面向车载/手持 32 线水平旋转雷达设计，移植至大俯仰安装角、固态雷达或无人机平台需重新调整角度网格和地面假设。
- 不支持离线双通“未来帧反推过去”的末尾闯入点清除，也以体素质心形式输出（不保留未体素化的原始密点云）。

## 第三方库与致谢

| 项目 | 用途 | 协议 |
|---|---|---|
| [Eigen3](https://gitlab.com/libeigen/eigen) | 空间位姿变换与三维几何向量计算 | MPL 2.0 |
| [PCL](https://pointclouds.org/) | `pcl::PointCloud<pcl::PointXYZ>` 点云载体 | BSD-3-Clause |

代码采用 [MIT License](LICENSE)。感谢 [SJTU-ViSYS/M2DGR](https://github.com/SJTU-ViSYS/M2DGR) 提供实车测试序列，上游完整三维激光惯性 SLAM 与前端动静分离实现见 [dynamic-lio-slam](https://github.com/hxfhxy/dynamic-lio-slam)。
