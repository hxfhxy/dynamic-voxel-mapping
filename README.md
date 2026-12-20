# Dynamic Voxel Mapping

A standalone C++17 voxel mapping and dynamic ghost-removal library extracted from the back end of the dynamic-lio-slam project. The library accepts sensor-frame XYZ clouds and their world poses. A deterministic ray-cast 3D scene demonstrates the effect of clearing dynamic returns while preserving static structure in regions with missing returns.

这是从原有 LiDAR-IMU SLAM 后端提取的三维体素建图和动态残影清理模块。库接口可以接收带位姿的 XYZ 点云序列，包括调用方读入的 PCD，也可以通过内置场景直接演示算法。独立演示使用已知位姿，便于单独衡量清障效果。

![三维点云清障对比演示](demo/preview.png)

## Run the demo / 运行演示

Dependencies on Ubuntu include a C++17 compiler, CMake, PCL, Eigen, pkg-config and Python 3. The interactive viewer uses a current Chromium or Firefox browser and works offline.

```bash
sudo apt install build-essential cmake libpcl-dev libeigen3-dev pkg-config python3
./run.sh
```

The script builds the library and demo, runs its regression test, generates the 72-keyframe courtyard scene, and writes an HTML replay and PCD files to a fresh directory under `output/`. Open the printed `index.html` directly in a browser. No internet connection or local web server is required.

- 播放、暂停和拖动时间滑块，观察行人及推车移动留下的点云残影。
- 拖动任一面板旋转三维点云，滚轮缩放，三个对照组共享相机。
- 点击标牌特写，观察静态标牌在传感器缺测后的保留效果。
- 通过 PCD 查看器打开三组最终地图和静态参考地图。

## Algorithm / 算法

1. Project each sensor scan into the global frame using its known pose and accumulate voxel centroids.
2. Rasterize the current scan into a 360 × 24 spherical depth image. Each cell stores the nearest measured range.
3. In a 0.45–10 m radial interval, compare candidate historical voxels against the current scan. Protect the sensor-relative ground estimate and recently matched voxels.
4. Accumulate free-space evidence when a finite measured return lies more than 0.25 m behind a historical voxel. Remove a voxel after at least two such observations and more clearance observations than keyframe hits.
5. In adaptive mode, keep voxels with four or more keyframe hits eligible for later clearing, and reduce the sensor-relative hard ground protection margin from 12 cm to 5 cm. For persistent voxels and those in the former 5–12 cm protection band, a measured ray segment must intersect the actual world-coordinate voxel before counting clearance evidence.
6. Preserve unobserved directions. An empty depth cell contains no physical measurement and supplies no free-space evidence.

The spatially indexed candidates avoid a full global-map sweep for each observation. The four clearing modes support controlled comparison. The viewer compares three modes side by side and allows switching the middle panel to the historical empty-bin rule.

| Mode | Treatment of missing returns |
|---|---|
| Disabled | No temporal clearance |
| LegacyOpenSky | Historical mode allowing empty high-elevation cells to count as clearance |
| FiniteReturns | Earlier finite-return baseline, retaining permanent protection of four-hit voxels |
| AdaptiveFiniteReturns (default) | Finite returns, revalidation of stable voxels and exact ray evidence for stable/near-ground voxels |

使用 `include/dynamic_voxel_mapping/voxel_map.hpp` 中的 `VoxelMap` 可直接把算法接入已有位姿和点云管线。它支持预检、增量融合和点云输出。原 SLAM 工程的上一版使用 `FiniteReturns`。独立仓库的默认模式为 `AdaptiveFiniteReturns`，两种模式可以直接使用同一组输入进行对照。

```cpp
#include "dynamic_voxel_mapping/voxel_map.hpp"

using namespace dynamic_voxel_mapping;
VoxelMap mapper({0.05, 2000000, ClearingMode::AdaptiveFiniteReturns});
mapper.addScan(sensor_cloud, world_from_sensor);
auto map_cloud = mapper.centroids(2);
```

The `world_from_sensor` pose is an Eigen::Isometry3d, and `sensor_cloud` is a PCL XYZ cloud. Keep a single leaf size and mode per instance. Integrate scans in time order. For a corrected trajectory, construct a fresh instance and replay the archived clouds at their corrected poses.

## Demo scene and results / 场景说明

The courtyard has walls, pillars, two pedestrians, a moving cart, a driveway and an elevated static sign. Each keyframe uses 32 vertical channels and a 0.5° horizontal angular step. Ray-box and ground intersections determine the nearest visible return, so objects occlude geometry behind them. Sensor poses are known, and the scene contains a controlled loss of returns around the sign after the first two frames. The scene is synthetic and deterministic, with no proprietary game or map assets.

The reference map uses the same ray directions and dropout pattern with dynamic objects removed. A map point farther than 9 cm from known static geometry is classified as residual. Static and sign coverage are the fractions of reference voxel centroids within 15 cm of the evaluated map. A partially observed reference sign can therefore have less than 100% baseline coverage.

| Final map (72 keyframes) | Residual moving-object points | Static coverage | Sign coverage |
|---|---:|---:|---:|
| No clearance | 6,213 | 99.08% | 69.69% |
| Historical rule | 327 | 98.34% | 0.00% |
| Finite returns | 327 | 99.08% | 69.69% |
| Adaptive finite returns | 0 | 99.08% | 69.69% |

上一版有限回波算法留下 327 个动态残留点。检查这些位置发现，其中 251 个命中了至少四个关键帧而退出候选集合，其余 76 个处于原 12 cm 地面保护带内。自适应有限回波清障重新评估这两类体素，使用实际射线与世界坐标体素盒求交来强化删点证据。本次确定性仿真结束时，按上述 9 cm 几何判据统计的动态残留为 0，静态结构和标牌的覆盖率均保持不变。

真实环境中的激光缺测、遮挡和位姿误差依然可能造成无法确认的残留。已知空间需要持续获得有效回波，才有足够依据更新历史占据状态。

### Real-world archive check / 真实归档对照

Using the same 146 archived M2DGR door_02 keyframe clouds and their fixed poses, the new implementation was independently reprojected and evaluated against the same lidar-observation proxies used for the prior ablation.

| Mode | Suspected ghost cells | Repeated-observation coverage | Persistent-observation coverage |
|---|---:|---:|---:|
| Finite returns | 626 | 97.699% | 99.431% |
| Adaptive finite returns | 607 | 97.601% | 99.413% |

The real-world test shows a modest residual reduction with a small coverage trade-off. These are raw-scan-derived proxies, since the real sequence has no point-level dynamic labels or complete static-map ground truth. The zero-residual result applies to the deterministic synthetic scene. The independent demo requires no real bag download.

## Layout

```
include/dynamic_voxel_mapping/voxel_map.hpp   Public mapping API
src/voxel_map.cpp                            Voxel fusion and clearing
demo/main.cpp                                Ray-cast scene and quantitative evaluation
demo/voxel_map_test.cpp                      Missing-return regression
demo/viewer.html                             Interactive 3D viewer template
demo/render.py                               Self-contained viewer generator
run.sh                                       Build, test, run and render
```

MIT license. See [LICENSE](LICENSE).
