#include "dynamic_voxel_mapping/voxel_map.hpp"

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

using namespace dynamic_voxel_mapping;

namespace
{
Cloud background()
{
  Cloud cloud;
  // Supply enough real returns, but no measured return in the forward,
  // positive-elevation direction tested below.
  for (int y = -20; y <= 20; ++y) {
    for (int z = 0; z < 8; ++z) {
      cloud.emplace_back(-4.0f, y * .1f, z * .1f);
    }
  }
  return cloud;
}

bool hasNear(const Cloud & cloud, const Eigen::Vector3d & target, double tolerance = .025)
{
  return std::any_of(cloud.begin(), cloud.end(), [&](const auto & p) {
    return (Eigen::Vector3d(p.x, p.y, p.z) - target).norm() < tolerance;
  });
}

bool hasPoint(const Cloud & cloud, float x)
{
  return std::any_of(cloud.begin(), cloud.end(), [x](const auto & p) {
    return std::abs(p.x - x) < .04f && std::abs(p.y) < .04f &&
      std::abs(p.z - .2f) < .04f;
  });
}
}  // namespace

int main()
{
  const auto pose = Eigen::Isometry3d::Identity();
  VoxelMap finite({.05, 10000, ClearingMode::FiniteReturns});
  VoxelMap legacy({.05, 10000, ClearingMode::LegacyOpenSky});
  VoxelMap raw({.05, 10000, ClearingMode::Disabled});
  auto first = background();
  first.emplace_back(2.f, 0.f, .2f);
  for (auto * map : {&finite, &legacy, &raw}) {
    map->addScan(first, pose);
    for (int i = 0; i < 2; ++i) {map->addScan(background(), pose);}
  }
  // Missing returns cannot prove clearance. The previous behavior did erase
  // this point. A measured return on the same ray now supplies evidence.
  if (!hasPoint(*finite.centroids(), 2.f) ||
    hasPoint(*legacy.centroids(), 2.f) || !hasPoint(*raw.centroids(), 2.f))
  {
    std::cerr << "Unknown-space preservation failed\n";
    return EXIT_FAILURE;
  }
  auto observed = background();
  observed.emplace_back(4.f, 0.f, .4f);
  finite.addScan(observed, pose);
  if (!hasPoint(*finite.centroids(), 2.f)) {return EXIT_FAILURE;}
  finite.addScan(observed, pose);
  if (hasPoint(*finite.centroids(), 2.f)) {
    std::cerr << "Finite return clearance failed\n";
    return EXIT_FAILURE;
  }
  const auto stale = finite.prepare(observed, pose);
  finite.addScan(observed, pose);
  try {
    finite.integrate(observed, pose, stale);
    std::cerr << "Stale preflight was accepted\n";
    return EXIT_FAILURE;
  } catch (const std::invalid_argument &) {}
  // A previously persistent voxel can become free. A nearby return in the
  // same angular bin is insufficient unless its ray crosses the exact voxel.
  VoxelMap adaptive({.05, 10000, ClearingMode::AdaptiveFiniteReturns});
  VoxelMap baseline({.05, 10000, ClearingMode::FiniteReturns});
  const Eigen::Vector3d stable_target(6.01, .01, .21);
  auto stable = background();
  stable.emplace_back(stable_target.x(), stable_target.y(), stable_target.z());
  for (auto * map : {&adaptive, &baseline}) {
    for (int i = 0; i < 4; ++i) {map->addScan(stable, pose);}
    for (int i = 0; i < 6; ++i) {map->addScan(background(), pose);}
  }
  auto nearby_beam = background();
  nearby_beam.emplace_back(8.0f, .12f, .28f);
  for (int i = 0; i < 6; ++i) {adaptive.addScan(nearby_beam, pose);}
  if (!hasNear(*adaptive.centroids(), stable_target)) {
    std::cerr << "An adjacent beam or unknown direction erased a persistent voxel\n";
    return EXIT_FAILURE;
  }
  auto crossing = background();
  const Eigen::Vector3d farther = stable_target * 1.5;
  crossing.emplace_back(farther.x(), farther.y(), farther.z());
  for (auto * map : {&adaptive, &baseline}) {
    for (int i = 0; i < 5; ++i) {map->addScan(crossing, pose);}
  }
  if (hasNear(*adaptive.centroids(), stable_target) ||
    !hasNear(*baseline.centroids(), stable_target))
  {
    std::cerr << "Persistent obstacle revalidation failed\n";
    return EXIT_FAILURE;
  }

  // A real low return 11 cm above the floor must be eligible for clearance,
  // while the measured floor itself remains protected.
  Eigen::Isometry3d raised = Eigen::Isometry3d::Identity();
  raised.translation().z() = 1.;
  auto floor = background();
  for (int y = -20; y <= 20; ++y) {floor.emplace_back(-3.f, y*.1f, -1.f);}
  const Eigen::Vector3d low_sensor(4.01, .01, -.89);
  const Eigen::Vector3d low_world = raised * low_sensor;
  auto obstacle = floor;
  obstacle.emplace_back(low_sensor.x(), low_sensor.y(), low_sensor.z());
  VoxelMap low({.05, 10000, ClearingMode::AdaptiveFiniteReturns});
  low.addScan(obstacle, raised);
  auto floor_return = floor;
  const Eigen::Vector3d floor_hit = low_sensor / .89;
  floor_return.emplace_back(floor_hit.x(), floor_hit.y(), floor_hit.z());
  for (int i = 0; i < 2; ++i) {low.addScan(floor_return, raised);}
  if (hasNear(*low.centroids(), low_world) ||
    !hasNear(*low.centroids(), raised * floor_hit))
  {
    std::cerr << "Near-ground obstacle clearance or ground protection failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "Unknown-space preservation, finite-ray clearance, stable-voxel "
    "revalidation, near-ground protection and preflight validation passed\n";
}
