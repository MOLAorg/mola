/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
*/

/**
 * @file   test-mola_metric_maps_voxelstatsmap.cpp
 * @brief  Test the VoxelStatsMap map class
 * @author Jose Luis Blanco Claraco
 * @date   Dec 02, 2026
 */

#include <mola_metric_maps/VoxelStatsMap.h>
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/serialization/CArchive.h>

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace
{
constexpr float VOXEL = 0.5f;

using idx_t = mola::VoxelStatsMap::global_index3d_t;

struct IdxLess
{
  bool operator()(const idx_t& a, const idx_t& b) const
  {
    return mola::index3d_hash<int32_t>()(a, b);
  }
};

mrpt::maps::CSimplePointsMap::Ptr randomCloud(
    std::mt19937& rng, size_t n, const Eigen::Vector3d& center, const Eigen::Vector3d& sigmas)
{
  std::normal_distribution<double> N01(0.0, 1.0);
  auto                             pc = mrpt::maps::CSimplePointsMap::Create();
  for (size_t i = 0; i < n; i++)
  {
    pc->insertPointFast(
        static_cast<float>(center.x() + sigmas.x() * N01(rng)),
        static_cast<float>(center.y() + sigmas.y() * N01(rng)),
        static_cast<float>(center.z() + sigmas.z() * N01(rng)));
  }
  return pc;
}

/** Points on a plane through `c`, spread `spread` in-plane, `thick` across. */
mrpt::maps::CSimplePointsMap::Ptr planeCloud(
    std::mt19937& rng, size_t n, const Eigen::Vector3d& c, const Eigen::Vector3d& normal,
    double spread, double thick)
{
  const Eigen::Vector3d nn = normal.normalized();
  const Eigen::Vector3d u  = nn.unitOrthogonal();
  const Eigen::Vector3d v  = nn.cross(u);

  std::uniform_real_distribution<double> U(-spread, spread);
  std::normal_distribution<double>       N(0.0, thick);
  auto                                   pc = mrpt::maps::CSimplePointsMap::Create();
  for (size_t i = 0; i < n; i++)
  {
    const Eigen::Vector3d p = c + U(rng) * u + U(rng) * v + N(rng) * nn;
    pc->insertPointFast(
        static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
  }
  return pc;
}

void insert(mola::VoxelStatsMap& m, const mrpt::maps::CPointsMap& pc)
{
  m.insertScan(pc, mrpt::poses::CPose3D::Identity(), {0, 0, 0});
}

// Running statistics against a brute-force weighted reference, over several
// scans with different point counts per cell.
void test_stats_vs_brute_force()
{
  std::mt19937        rng(42);
  mola::VoxelStatsMap m(VOXEL);

  // Reference: every point with its weight, per cell.
  struct Sample
  {
    Eigen::Vector3d p;
    double          w;
  };
  std::map<idx_t, std::vector<Sample>, IdxLess> ref;

  for (int scan = 0; scan < 6; scan++)
  {
    // A cloud spread over a few cells, with uneven densities:
    auto pc =
        randomCloud(rng, 50 + 70 * static_cast<size_t>(scan), {0.6, 0.3, -0.2}, {0.4, 0.3, 0.05});

    // Per-scan counts per cell, for the 1/n weights:
    std::map<idx_t, size_t, IdxLess> counts;
    for (size_t i = 0; i < pc->size(); i++)
    {
      float x = 0;
      float y = 0;
      float z = 0;
      pc->getPoint(i, x, y, z);
      counts[m.coordToGlobalIdx(x, y, z)]++;
    }
    for (size_t i = 0; i < pc->size(); i++)
    {
      float x = 0;
      float y = 0;
      float z = 0;
      pc->getPoint(i, x, y, z);
      const auto idx = m.coordToGlobalIdx(x, y, z);
      ref[idx].push_back({Eigen::Vector3d(x, y, z), 1.0 / static_cast<double>(counts[idx])});
    }
    insert(m, *pc);
  }
  ASSERT_EQUAL_(m.scansInserted(), 6U);
  ASSERT_EQUAL_(m.size(), ref.size());

  size_t checked = 0;
  for (const auto& [idx, samples] : ref)
  {
    double          W    = 0;
    double          W2   = 0;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto& s : samples)
    {
      W += s.w;
      W2 += s.w * s.w;
      mean += s.w * s.p;
    }
    mean /= W;

    const auto st = m.cellStats(idx);
    ASSERT_(st.has_value());
    ASSERT_EQUAL_(st->points, samples.size());
    ASSERT_NEAR_((Eigen::Vector3d(st->mean.x, st->mean.y, st->mean.z) - mean).norm(), 0.0, 1e-5);

    if (samples.size() < 3)
    {
      continue;
    }
    Eigen::Matrix3d S = Eigen::Matrix3d::Zero();
    for (const auto& s : samples)
    {
      S += s.w * (s.p - mean) * (s.p - mean).transpose();
    }
    const Eigen::Matrix3d cov = S / (W - W2 / W);
    const double          err = (st->cov.asEigen() - cov).cwiseAbs().maxCoeff();
    ASSERT_LT_(err, 1e-5 + 1e-4 * cov.cwiseAbs().maxCoeff());
    checked++;
  }
  ASSERT_GT_(checked, 3U);
  std::cout << "test_stats_vs_brute_force: OK (" << checked << " cells)\n";
}

// A scan counts once per cell, however many of its points land there.
void test_equal_weight_per_scan()
{
  mola::VoxelStatsMap m(VOXEL);

  auto dense = mrpt::maps::CSimplePointsMap::Create();
  for (int i = 0; i < 100; i++)
  {
    dense->insertPointFast(0.1f, 0.1f, 0.1f);
  }
  auto sparse = mrpt::maps::CSimplePointsMap::Create();
  sparse->insertPointFast(0.3f, 0.1f, 0.1f);

  insert(m, *dense);
  insert(m, *sparse);

  const auto st = m.cellStats(idx_t(0, 0, 0));
  ASSERT_(st.has_value());
  ASSERT_NEAR_(st->mean.x, 0.2, 1e-6);  // not 0.102
  ASSERT_EQUAL_(st->scans, 2U);
  ASSERT_EQUAL_(st->points, 101U);
  std::cout << "test_equal_weight_per_scan: OK\n";
}

// Plane, Gaussian, and the plane ratio test on a line-like cell.
void test_model_selection()
{
  std::mt19937 rng(7);

  mola::VoxelStatsMap m(VOXEL);
  m.insertionOptions.min_scans_active = 1;

  const Eigen::Vector3d n(0.3, -0.2, 1.0);
  insert(m, *planeCloud(rng, 300, {0.25, 0.25, 0.25}, n, 0.2, 0.005));  // thin plane
  insert(m, *randomCloud(rng, 300, {1.25, 0.25, 0.25}, {0.08, 0.08, 0.08}));  // blob
  {
    auto line = mrpt::maps::CSimplePointsMap::Create();
    for (int i = 0; i < 50; i++)
    {
      line->insertPointFast(
          2.05f + 0.008f * float(i), 0.25f + 0.001f * float(i % 5 - 2),
          0.25f + 0.001f * float(i % 7 - 3));
    }
    insert(m, *line);  // line
  }

  {
    const auto* c = m.nn_search_cell({0.25f, 0.25f, 0.25f}, false).cell;
    ASSERT_(c != nullptr);
    ASSERT_(c->model == mp2p_icp::CellModel::Plane);
    const Eigen::Vector3d nc(c->normal.x, c->normal.y, c->normal.z);
    ASSERT_GT_(std::abs(nc.dot(n.normalized())), 0.999);
    ASSERT_LT_(std::sqrt(c->thickness2), 0.01);
  }
  {
    const auto* c = m.nn_search_cell({1.25f, 0.25f, 0.25f}, false).cell;
    ASSERT_(c != nullptr);
    ASSERT_(c->model == mp2p_icp::CellModel::Gaussian);
  }
  {
    // Thin but not spread: no reliable normal, so a Gaussian...
    const auto* c = m.nn_search_cell({2.2f, 0.25f, 0.25f}, false).cell;
    ASSERT_(c != nullptr);
    ASSERT_(c->model == mp2p_icp::CellModel::Gaussian);
  }
  {
    // ...unless the ratio test is disabled:
    mola::VoxelStatsMap m2(VOXEL);
    m2.insertionOptions.min_scans_active = 1;
    m2.insertionOptions.plane_min_ratio  = 0;
    auto line                            = mrpt::maps::CSimplePointsMap::Create();
    for (int i = 0; i < 50; i++)
    {
      line->insertPointFast(
          0.05f + 0.008f * float(i), 0.25f + 0.001f * float(i % 5 - 2),
          0.25f + 0.001f * float(i % 7 - 3));
    }
    insert(m2, *line);
    const auto* c = m2.nn_search_cell({0.2f, 0.25f, 0.25f}, false).cell;
    ASSERT_(c != nullptr);
    ASSERT_(c->model == mp2p_icp::CellModel::Plane);
  }
  std::cout << "test_model_selection: OK\n";
}

// Maturity in scans and points, with the warm-up of a new map.
void test_maturity()
{
  std::mt19937        rng(3);
  mola::VoxelStatsMap m(VOXEL);
  m.insertionOptions.min_scans_active  = 3;
  m.insertionOptions.min_points_active = 5;

  const Eigen::Vector3d       nz(0, 0, 1);
  const mrpt::math::TPoint3Df qA(0.25f, 0.25f, 0.25f);
  const mrpt::math::TPoint3Df qB(1.25f, 0.25f, 0.25f);

  // Scan 1 sees A. After one scan, cells need one scan.
  insert(m, *planeCloud(rng, 40, {0.25, 0.25, 0.25}, nz, 0.2, 0.002));
  ASSERT_EQUAL_(m.effectiveMinScans(), 1U);
  ASSERT_(m.nn_search_cell(qA, false).cell != nullptr);

  // Scan 2 sees A and B: during the warm-up both are active.
  {
    auto pc = planeCloud(rng, 40, {0.25, 0.25, 0.25}, nz, 0.2, 0.002);
    pc->insertAnotherMap(planeCloud(rng, 40, {1.25, 0.25, 0.25}, nz, 0.2, 0.002).get(), {});
    insert(m, *pc);
  }
  ASSERT_EQUAL_(m.effectiveMinScans(), 2U);
  ASSERT_(m.nn_search_cell(qA, false).cell != nullptr);
  ASSERT_(m.nn_search_cell(qB, false).cell == nullptr);  // one scan only
  ASSERT_(m.nn_search_cell(qB, false).supported);  // but it exists

  // Scan 3 sees A only: A has 3 scans, B still 1.
  insert(m, *planeCloud(rng, 40, {0.25, 0.25, 0.25}, nz, 0.2, 0.002));
  ASSERT_EQUAL_(m.effectiveMinScans(), 3U);
  ASSERT_(m.nn_search_cell(qA, false).cell != nullptr);
  ASSERT_(m.nn_search_cell(qB, false).cell == nullptr);

  // Too few points: no model, whatever the scans.
  {
    mola::VoxelStatsMap m2(VOXEL);
    m2.insertionOptions.min_scans_active = 1;
    auto pc                              = mrpt::maps::CSimplePointsMap::Create();
    for (int i = 0; i < 4; i++)
    {
      pc->insertPointFast(0.1f * float(i), 0.1f, 0.2f + 0.01f * float(i));
    }
    insert(m2, *pc);
    ASSERT_(m2.nn_search_cell({0.1f, 0.1f, 0.2f}, false).cell == nullptr);
  }
  std::cout << "test_maturity: OK\n";
}

// The own cell first, then the closest active neighbor within a diagonal.
void test_neighbor_fallback()
{
  std::mt19937        rng(5);
  mola::VoxelStatsMap m(VOXEL);
  m.insertionOptions.min_scans_active = 1;

  const Eigen::Vector3d nz(0, 0, 1);
  insert(m, *planeCloud(rng, 100, {0.25, 0.25, 0.10}, nz, 0.2, 0.002));
  insert(m, *planeCloud(rng, 100, {0.75, 0.25, 0.40}, nz, 0.2, 0.002));

  // The cell above the first one is empty:
  const mrpt::math::TPoint3Df q(0.45f, 0.25f, 0.60f);
  ASSERT_(m.nn_search_cell(q, false).cell == nullptr);
  const auto* c = m.nn_search_cell(q, true).cell;
  ASSERT_(c != nullptr);
  ASSERT_(m.nn_search_cell(q, true).from_neighbor);
  ASSERT_NEAR_(c->mean.x, 0.75f, 0.05f);  // the second one is closer

  // Two cells away: nothing.
  ASSERT_(m.nn_search_cell({0.30f, 0.25f, 1.30f}, true).cell == nullptr);
  ASSERT_(!m.nn_search_cell({0.30f, 0.25f, 1.30f}, true).supported);
  std::cout << "test_neighbor_fallback: OK\n";
}

// Insertion through insertObservation() and a moving pose, pruning, and the
// serialization round trip.
void test_observation_pruning_serialization()
{
  std::mt19937        rng(11);
  mola::VoxelStatsMap m(VOXEL);
  m.insertionOptions.remove_cells_farther_than = 2.0;

  const Eigen::Vector3d nz(0, 0, 1);
  for (int k = 0; k < 4; k++)
  {
    mrpt::obs::CObservationPointCloud obs;
    obs.pointcloud = planeCloud(rng, 400, {0, 0, -1.0}, nz, 1.0, 0.003);
    m.insertObservation(obs, mrpt::poses::CPose3D::FromTranslation(0.5 * k, 0, 0));
  }
  // The floor, seen from robot poses along x, ends up from -1 to 2.5 m:
  const auto bb = m.boundingBox();
  ASSERT_LT_(bb.min.x, -0.4f);
  ASSERT_GT_(bb.max.x, 2.0f);

  // A far insertion prunes everything near the origin:
  {
    mrpt::obs::CObservationPointCloud obs;
    obs.pointcloud = planeCloud(rng, 400, {0, 0, -1.0}, nz, 1.0, 0.003);
    m.insertObservation(obs, mrpt::poses::CPose3D::FromTranslation(20.0, 0, 0));
  }
  {
    const auto bb2 = m.boundingBox();
    ASSERT_GT_(bb2.min.x, 17.0f);
  }

  // Round trip:
  mrpt::io::CMemoryStream buf;
  auto                    arch = mrpt::serialization::archiveFrom(buf);
  arch << m;
  buf.Seek(0);
  mola::VoxelStatsMap m2;
  arch >> m2;
  ASSERT_EQUAL_(m2.size(), m.size());
  ASSERT_EQUAL_(m2.scansInserted(), m.scansInserted());
  m.visitAllCells(
      [&](const idx_t& idx, const mola::VoxelStatsMap::Cell& c)
      {
        const auto s2 = m2.cellStats(idx);
        ASSERT_(s2.has_value());
        ASSERT_EQUAL_(s2->points, c.points);
        const auto s1 = m.cellStats(idx);
        ASSERT_NEAR_((s1->mean - s2->mean).norm(), 0.0, 1e-9);
        ASSERT_(s1->model == s2->model);
      });
  std::cout << "test_observation_pruning_serialization: OK\n";
}

using index_tuple_t = std::tuple<int32_t, int32_t, int32_t>;

index_tuple_t toTuple(const idx_t& i) { return {i.cx, i.cy, i.cz}; }

std::set<index_tuple_t> indicesOf(const mola::VoxelStatsMap& m)
{
  std::set<index_tuple_t> out;
  for (const auto& [idx, c] : m.cells())
  {
    out.insert(toTuple(idx));
  }
  return out;
}

int64_t chebyshev(const index_tuple_t& a, const index_tuple_t& b)
{
  return std::max(
      {std::abs(std::get<0>(a) - std::get<0>(b)), std::abs(std::get<1>(a) - std::get<1>(b)),
       std::abs(std::get<2>(a) - std::get<2>(b))});
}

// Removes the indices farther than maxDist from c, and returns how many.
size_t pruneExhaustively(std::set<index_tuple_t>& indices, const index_tuple_t& c, int64_t maxDist)
{
  size_t removed = 0;
  for (auto it = indices.begin(); it != indices.end();)
  {
    if (chebyshev(*it, c) > maxDist)
    {
      it = indices.erase(it);
      removed++;
    }
    else
    {
      ++it;
    }
  }
  return removed;
}

// A path that crosses the origin of the indices and comes back.
mrpt::math::TPoint3D robotOnPath(int k)
{
  const double x = 90.0 * std::sin(0.08 * k) - 20.0;
  return {x, 0.3 * x, 0.05 * x};
}

mrpt::maps::CSimplePointsMap randomScan(std::mt19937& rng, const mrpt::math::TPoint3D& robot)
{
  mrpt::maps::CSimplePointsMap pts;
  for (int i = 0; i < 300; i++)
  {
    pts.insertPoint(
        static_cast<float>(robot.x + std::uniform_real_distribution<double>(-70.0, 70.0)(rng)),
        static_cast<float>(robot.y + std::uniform_real_distribution<double>(-70.0, 70.0)(rng)),
        static_cast<float>(robot.z + std::uniform_real_distribution<double>(-5.0, 5.0)(rng)));
  }
  return pts;
}

void addIndices(
    std::set<index_tuple_t>& indices, const mola::VoxelStatsMap& m,
    const mrpt::maps::CSimplePointsMap& pts)
{
  for (size_t i = 0; i < pts.size(); i++)
  {
    float px = 0;
    float py = 0;
    float pz = 0;
    pts.getPoint(i, px, py, pz);
    indices.insert(toTuple(m.coordToGlobalIdx(px, py, pz)));
  }
}

// Reads a copy of a map into another one that is in use.
void copyBySerialization(const mola::VoxelStatsMap& from, mola::VoxelStatsMap& to)
{
  mrpt::io::CMemoryStream buf;
  auto                    arch = mrpt::serialization::archiveFrom(buf);
  arch << from;
  buf.Seek(0);
  arch >> to;
}

// The cells left after each scan are those of an exhaustive search, also after the
// changes that do not go through the insertion.
void test_pruning_vs_brute_force()
{
  mola::VoxelStatsMap m(0.5f);
  constexpr double    EXTENT  = 60.0;
  const int64_t       maxDist = static_cast<int64_t>(std::ceil(EXTENT / 0.5));

  std::set<index_tuple_t> expected;

  std::mt19937 rng(7);
  size_t       pruned = 0;
  for (int k = 0; k < 120; k++)
  {
    // Off, for a while, and on again:
    m.insertionOptions.remove_cells_farther_than = (k >= 60 && k < 70) ? 0.0 : EXTENT;
    m.insertionOptions.max_cells                 = (k >= 60 && k < 70) ? 0 : 1000000;

    const auto robot = robotOnPath(k);
    const auto pts   = randomScan(rng, robot);

    if (m.insertionOptions.remove_cells_farther_than > 0)
    {
      const auto c = toTuple(m.coordToGlobalIdx(robot.x, robot.y, robot.z));
      pruned += pruneExhaustively(expected, c, maxDist);
    }
    addIndices(expected, m, pts);
    m.insertScan(pts, mrpt::poses::CPose3D::Identity(), robot);
    ASSERT_(indicesOf(m) == expected);

    if (k == 30)
    {
      m.transform_map_left_multiply(mrpt::poses::CPose3D(10.0, -5.0, 1.0, 0.2, 0, 0));
      expected = indicesOf(m);
    }
    if (k == 50)
    {
      mola::VoxelStatsMap loaded;
      copyBySerialization(m, loaded);
      m = loaded;
      ASSERT_(indicesOf(m) == expected);
    }
    if (k == 80)
    {
      mola::VoxelStatsMap          other(0.5f);
      mrpt::maps::CSimplePointsMap more;
      more.insertPoint(500.0f, 0.0f, 0.0f);  // far, for the next pruning
      more.insertPoint(static_cast<float>(robot.x), static_cast<float>(robot.y), 3.0f);
      other.insertScan(more, mrpt::poses::CPose3D::Identity(), {0, 0, 0});
      m.merge_with(other);
      expected = indicesOf(m);
    }
  }
  ASSERT_GT_(pruned, 1000U);
  std::cout << "test_pruning_vs_brute_force: OK\n";
}

// The same with a limit on the number of cells only: those left are as near as the
// last one that fits, ties included.
void test_pruning_by_count_vs_brute_force()
{
  constexpr size_t MAX_CELLS = 3000;

  mola::VoxelStatsMap m(0.5f);
  m.insertionOptions.remove_cells_farther_than = 0;
  m.insertionOptions.max_cells                 = MAX_CELLS;

  std::set<index_tuple_t> expected;

  std::mt19937 rng(9);
  size_t       pruned = 0;
  size_t       ties   = 0;
  for (int k = 0; k < 80; k++)
  {
    const auto robot = robotOnPath(k);
    const auto pts   = randomScan(rng, robot);

    if (expected.size() > MAX_CELLS)
    {
      const auto           c = toTuple(m.coordToGlobalIdx(robot.x, robot.y, robot.z));
      std::vector<int64_t> dists;
      for (const auto& i : expected)
      {
        dists.push_back(chebyshev(i, c));
      }
      std::sort(dists.begin(), dists.end());
      pruned += pruneExhaustively(expected, c, dists[MAX_CELLS - 1]);
      ties += expected.size() - MAX_CELLS;
    }
    addIndices(expected, m, pts);
    m.insertScan(pts, mrpt::poses::CPose3D::Identity(), robot);
    ASSERT_(indicesOf(m) == expected);

    if (k == 4)
    {
      // Still under the limit, and read into a map that had other cells:
      ASSERT_LT_(expected.size(), MAX_CELLS);
      mola::VoxelStatsMap used(0.5f);
      used.insertionOptions = m.insertionOptions;
      used.insertScan(randomScan(rng, {500.0, 0, 0}), mrpt::poses::CPose3D::Identity(), {0, 0, 0});
      copyBySerialization(m, used);
      m = used;
      ASSERT_(indicesOf(m) == expected);
    }
  }
  ASSERT_GT_(pruned, 1000U);
  ASSERT_GT_(ties, 0U);
  std::cout << "test_pruning_by_count_vs_brute_force: OK\n";
}

// Forgetting keeps the covariance and lowers the weight of the past.
void test_max_scans_per_cell()
{
  mola::VoxelStatsMap m(VOXEL);
  m.insertionOptions.max_scans_per_cell = 2;

  for (int k = 0; k < 4; k++)
  {
    auto pc = mrpt::maps::CSimplePointsMap::Create();
    pc->insertPointFast(0.1f, 0.1f, 0.1f);
    insert(m, *pc);
  }
  auto pc = mrpt::maps::CSimplePointsMap::Create();
  pc->insertPointFast(0.4f, 0.1f, 0.1f);
  insert(m, *pc);

  // Past weight capped at 2, so the new point weighs 1/3:
  const auto st = m.cellStats(idx_t(0, 0, 0));
  ASSERT_NEAR_(st->mean.x, 0.2, 1e-6);
  std::cout << "test_max_scans_per_cell: OK\n";
}

// The cell ceiling keeps exactly the nearest cells, points that cannot be
// indexed are skipped, and the forgetting cap needs unit scan weights.
void test_limits_and_guards()
{
  {
    mola::VoxelStatsMap m(VOXEL);
    m.insertionOptions.max_cells = 2;
    auto pc                      = mrpt::maps::CSimplePointsMap::Create();
    pc->insertPointFast(0.25f, 0.25f, 0.25f);  // Chebyshev distance 0
    pc->insertPointFast(1.25f, 0.25f, 0.25f);  // 2
    pc->insertPointFast(2.25f, 0.25f, 0.25f);  // 4
    insert(m, *pc);
    ASSERT_EQUAL_(m.cells().size(), 3U);
    // Limits apply at the start of the next insertion:
    insert(m, *mrpt::maps::CSimplePointsMap::Create());
    ASSERT_EQUAL_(m.cells().size(), 2U);
    ASSERT_(m.cellStats(idx_t(4, 0, 0)) == std::nullopt);
  }
  {
    mola::VoxelStatsMap m(VOXEL);
    auto                pc = mrpt::maps::CSimplePointsMap::Create();
    pc->insertPointFast(0.25f, 0.25f, 0.25f);
    pc->insertPointFast(std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f);
    pc->insertPointFast(1e30f, 0.0f, 0.0f);
    insert(m, *pc);
    ASSERT_EQUAL_(m.cells().size(), 1U);
    ASSERT_(
        m.nn_search_cell({std::numeric_limits<float>::quiet_NaN(), 0, 0}, true).cell == nullptr);
  }
  {
    mola::VoxelStatsMap m(VOXEL);
    m.insertionOptions.equal_weight_per_scan = false;
    m.insertionOptions.max_scans_per_cell    = 2;
    bool thrown                              = false;
    try
    {
      insert(m, *mrpt::maps::CSimplePointsMap::Create());
    }
    catch (const std::exception&)
    {
      thrown = true;
    }
    ASSERT_(thrown);
  }
  std::cout << "test_limits_and_guards: OK\n";
}

/// A reference sample: a point with the weight the map gave it.
struct WeightedPoint
{
  Eigen::Vector3d p;
  double          w;
};

/** Inserts `nScans` scans of a mixed scene (floor, wall, blobs) into `m`, and
 *  returns every point with its weight, grouped by the cell it went to. */
std::map<idx_t, std::vector<WeightedPoint>, IdxLess> fillMixedScene(
    mola::VoxelStatsMap& m, std::mt19937& rng, int nScans)
{
  std::map<idx_t, std::vector<WeightedPoint>, IdxLess> ref;
  for (int scan = 0; scan < nScans; scan++)
  {
    auto pc = planeCloud(rng, 600, {1.0, 1.0, -0.8}, {0.05, -0.03, 1.0}, 2.0, 0.01);
    pc->insertAnotherMap(
        planeCloud(rng, 400, {3.1, 1.0, 0.5}, {1.0, 0.1, 0.0}, 1.5, 0.01).get(), {});
    pc->insertAnotherMap(randomCloud(rng, 200, {0.3, 2.2, 0.4}, {0.3, 0.2, 0.3}).get(), {});

    std::map<idx_t, size_t, IdxLess> counts;
    for (size_t i = 0; i < pc->size(); i++)
    {
      float x = 0;
      float y = 0;
      float z = 0;
      pc->getPoint(i, x, y, z);
      counts[m.coordToGlobalIdx(x, y, z)]++;
    }
    for (size_t i = 0; i < pc->size(); i++)
    {
      float x = 0;
      float y = 0;
      float z = 0;
      pc->getPoint(i, x, y, z);
      const auto idx = m.coordToGlobalIdx(x, y, z);
      ref[idx].push_back({Eigen::Vector3d(x, y, z), 1.0 / static_cast<double>(counts[idx])});
    }
    insert(m, *pc);
  }
  return ref;
}

/// A tilt of ~9 deg with a yaw and a shift: a frame change of the size a
/// leveling makes, and one that moves cells across voxel boundaries.
mrpt::poses::CPose3D aFrameChange()
{
  return mrpt::poses::CPose3D::FromXYZYawPitchRoll(
      0.37, -0.21, 0.13, mrpt::DEG2RAD(12.0), mrpt::DEG2RAD(7.0), mrpt::DEG2RAD(-5.5));
}

// A frame change gives, for each new cell, the statistics of the moved points
// of the old cells whose moved means fall in it.
void test_frame_change_is_the_moved_union()
{
  std::mt19937        rng(21);
  mola::VoxelStatsMap m(VOXEL);
  const auto          ref = fillMixedScene(m, rng, 6);
  ASSERT_EQUAL_(m.size(), ref.size());

  const auto b = aFrameChange();

  // Where each old cell goes, from its own mean:
  std::map<idx_t, std::vector<WeightedPoint>, IdxLess> expected;
  std::map<idx_t, uint16_t, IdxLess>                   expectedScans;
  std::map<idx_t, size_t, IdxLess>                     sources;
  for (const auto& [idx, samples] : ref)
  {
    const auto st  = m.cellStats(idx);
    const auto dst = b.composePoint(st->mean);
    const auto ni  = m.coordToGlobalIdx(dst.x, dst.y, dst.z);
    for (const auto& s : samples)
    {
      const auto q = b.composePoint(mrpt::math::TPoint3D(s.p.x(), s.p.y(), s.p.z()));
      expected[ni].push_back({Eigen::Vector3d(q.x, q.y, q.z), s.w});
    }
    expectedScans[ni] = std::max(expectedScans[ni], st->scans);
    sources[ni]++;
  }

  const auto scansBefore = m.scansInserted();
  m.transform_map_left_multiply(b);

  ASSERT_EQUAL_(m.scansInserted(), scansBefore);
  ASSERT_EQUAL_(m.size(), expected.size());

  size_t merged = 0;
  for (const auto& [idx, samples] : expected)
  {
    double          W    = 0;
    double          W2   = 0;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto& s : samples)
    {
      W += s.w;
      W2 += s.w * s.w;
      mean += s.w * s.p;
    }
    mean /= W;

    const auto st = m.cellStats(idx);
    ASSERT_(st.has_value());
    ASSERT_EQUAL_(st->points, samples.size());
    ASSERT_EQUAL_(st->scans, expectedScans[idx]);
    ASSERT_NEAR_((Eigen::Vector3d(st->mean.x, st->mean.y, st->mean.z) - mean).norm(), 0.0, 1e-5);

    if (W - W2 / W > 1e-9)
    {
      Eigen::Matrix3d S = Eigen::Matrix3d::Zero();
      for (const auto& s : samples)
      {
        S += s.w * (s.p - mean) * (s.p - mean).transpose();
      }
      const Eigen::Matrix3d cov = S / (W - W2 / W);
      const double          err = (st->cov.asEigen() - cov).cwiseAbs().maxCoeff();
      ASSERT_LT_(err, 1e-5 + 1e-4 * cov.cwiseAbs().maxCoeff());
    }
    merged += sources[idx] > 1 ? 1 : 0;
  }
  // Both paths were exercised: moved cells and merged ones.
  ASSERT_GT_(merged, 0U);
  ASSERT_LT_(merged, expected.size());
  std::cout << "test_frame_change_is_the_moved_union: OK (" << expected.size() << " cells, "
            << merged << " merged)\n";
}

// Cells that do not collide keep their model, turned with the frame, and stay
// reachable by a query at the moved position.
void test_frame_change_keeps_models()
{
  std::mt19937        rng(8);
  mola::VoxelStatsMap m(VOXEL);
  m.insertionOptions.min_scans_active = 2;

  // Small patches well inside cells that are far apart:
  const Eigen::Vector3d               n(0.2, -0.1, 1.0);
  std::vector<mrpt::math::TPoint3D>   centers;
  std::vector<mp2p_icp::CellModel>    models;
  std::vector<mrpt::math::TVector3Df> normals;
  for (int scan = 0; scan < 3; scan++)
  {
    auto pc = mrpt::maps::CSimplePointsMap::Create();
    for (int k = 0; k < 6; k++)
    {
      const Eigen::Vector3d c(0.25 + 2.0 * k, 0.25 + 1.0 * (k % 2), 0.25);
      if (k % 3 == 2)
      {
        pc->insertAnotherMap(randomCloud(rng, 80, c, {0.04, 0.04, 0.04}).get(), {});
      }
      else
      {
        pc->insertAnotherMap(planeCloud(rng, 80, c, n, 0.08, 0.002).get(), {});
      }
    }
    insert(m, *pc);
  }
  for (int k = 0; k < 6; k++)
  {
    const mrpt::math::TPoint3D q(0.25 + 2.0 * k, 0.25 + 1.0 * (k % 2), 0.25);
    const auto*                c = m.nn_search_cell(q.cast<float>(), false).cell;
    ASSERT_(c != nullptr);
    centers.push_back(c->mean.cast<double>());
    models.push_back(c->model);
    normals.push_back(c->normal);
  }

  const auto b = aFrameChange();
  const auto R = b.getRotationMatrix().asEigen();
  m.transform_map_left_multiply(b);
  ASSERT_EQUAL_(m.size(), 6U);

  for (size_t k = 0; k < centers.size(); k++)
  {
    const auto  q = b.composePoint(centers[k]);
    const auto* c = m.nn_search_cell(q.cast<float>(), false).cell;
    ASSERT_(c != nullptr);
    ASSERT_(c->model == models[k]);
    ASSERT_NEAR_((c->mean.cast<double>() - q).norm(), 0.0, 1e-5);
    if (c->model == mp2p_icp::CellModel::Plane)
    {
      const Eigen::Vector3d n0(normals[k].x, normals[k].y, normals[k].z);
      const Eigen::Vector3d n1(c->normal.x, c->normal.y, c->normal.z);
      ASSERT_GT_(std::abs(n1.dot(R * n0)), 0.99999);
    }
  }
  std::cout << "test_frame_change_keeps_models: OK\n";
}

// The identity leaves every cell as it was.
void test_identity_frame_change()
{
  std::mt19937        rng(4);
  mola::VoxelStatsMap m(VOXEL);
  fillMixedScene(m, rng, 3);
  const mola::VoxelStatsMap before = m;

  m.transform_map_left_multiply(mrpt::poses::CPose3D::Identity());
  ASSERT_EQUAL_(m.size(), before.size());
  before.visitAllCells(
      [&](const idx_t& idx, const mola::VoxelStatsMap::Cell& c)
      {
        const auto s0 = before.cellStats(idx);
        const auto s1 = m.cellStats(idx);
        ASSERT_(s1.has_value());
        ASSERT_EQUAL_(s1->points, c.points);
        ASSERT_EQUAL_(s1->scans, c.scans);
        ASSERT_(s1->model == s0->model);
        ASSERT_NEAR_((s1->mean - s0->mean).norm(), 0.0, 1e-6);
        ASSERT_LT_((s1->cov.asEigen() - s0->cov.asEigen()).cwiseAbs().maxCoeff(), 1e-7);
      });
  // Means on a voxel boundary stay in their voxels, as a frame change and as
  // a merge into an empty map:
  {
    mola::VoxelStatsMap edge(VOXEL);
    auto                pc = mrpt::maps::CSimplePointsMap::Create();
    pc->insertPointFast(-1e-9f, 0.1f, 0.1f);
    pc->insertPointFast(+1e-9f, 0.1f, 0.1f);
    insert(edge, *pc);
    ASSERT_EQUAL_(edge.size(), 2U);

    mola::VoxelStatsMap merged(VOXEL);
    merged.merge_with(edge);
    ASSERT_EQUAL_(merged.size(), 2U);

    edge.transform_map_left_multiply(mrpt::poses::CPose3D::Identity());
    ASSERT_EQUAL_(edge.size(), 2U);
    for (const auto* m2 : {&edge, &merged})
    {
      ASSERT_EQUAL_(m2->cellStats(idx_t(-1, 0, 0))->points, 1U);
      ASSERT_EQUAL_(m2->cellStats(idx_t(0, 0, 0))->points, 1U);
    }
  }
  std::cout << "test_identity_frame_change: OK\n";
}

// A frame change that would move a cell out of the indexable range throws, and
// leaves the map as it was.
void test_frame_change_out_of_range()
{
  mola::VoxelStatsMap m(0.01f);
  auto                pc = mrpt::maps::CSimplePointsMap::Create();
  pc->insertPointFast(0.105f, 0.0f, 0.0f);
  pc->insertPointFast(5.0e6f, 0.0f, 0.0f);
  insert(m, *pc);
  ASSERT_EQUAL_(m.size(), 2U);
  const auto before = m.cellStats(m.coordToGlobalIdx(0.105, 0.0, 0.0));
  ASSERT_(before.has_value());

  // 5e6 m + 0.6e6 m is beyond 2^29 cells of 1 cm:
  const auto far    = mrpt::poses::CPose3D::FromTranslation(0.6e6, 0, 0);
  bool       thrown = false;
  try
  {
    m.transform_map_left_multiply(far);
  }
  catch (const std::exception&)
  {
    thrown = true;
  }
  ASSERT_(thrown);
  ASSERT_EQUAL_(m.size(), 2U);
  const auto after = m.cellStats(m.coordToGlobalIdx(0.105, 0.0, 0.0));
  ASSERT_(after.has_value());
  ASSERT_EQUAL_(after->points, before->points);
  ASSERT_NEAR_((after->mean - before->mean).norm(), 0.0, 1e-12);

  mola::VoxelStatsMap dst(0.01f);
  thrown = false;
  try
  {
    dst.merge_with(m, far);
  }
  catch (const std::exception&)
  {
    thrown = true;
  }
  ASSERT_(thrown);
  ASSERT_EQUAL_(dst.size(), 0U);
  std::cout << "test_frame_change_out_of_range: OK\n";
}

// Merging two maps gives the map of all their scans; scan counts add up.
void test_merge_with()
{
  std::mt19937        rngA(31);
  std::mt19937        rngB(32);
  std::mt19937        rngAll(31);
  mola::VoxelStatsMap a(VOXEL);
  mola::VoxelStatsMap b(VOXEL);
  mola::VoxelStatsMap all(VOXEL);
  fillMixedScene(a, rngA, 3);
  fillMixedScene(b, rngB, 2);
  // The same scans, one after the other, in a single map:
  fillMixedScene(all, rngAll, 3);
  {
    std::mt19937 rngB2(32);
    fillMixedScene(all, rngB2, 2);
  }

  a.merge_with(b);
  ASSERT_EQUAL_(a.scansInserted(), 5U);
  ASSERT_EQUAL_(a.size(), all.size());
  all.visitAllCells(
      [&](const idx_t& idx, const mola::VoxelStatsMap::Cell& c)
      {
        const auto s0 = all.cellStats(idx);
        const auto s1 = a.cellStats(idx);
        ASSERT_(s1.has_value());
        ASSERT_EQUAL_(s1->points, c.points);
        ASSERT_EQUAL_(s1->scans, c.scans);
        ASSERT_NEAR_((s1->mean - s0->mean).norm(), 0.0, 1e-5);
        ASSERT_LT_(
            (s1->cov.asEigen() - s0->cov.asEigen()).cwiseAbs().maxCoeff(),
            1e-5 + 1e-4 * s0->cov.asEigen().cwiseAbs().maxCoeff());
      });

  // With a pose, source cells that meet each other saw the same source scans:
  // merged into an empty map, the source is just moved.
  {
    std::mt19937        rng(33);
    mola::VoxelStatsMap src(VOXEL);
    fillMixedScene(src, rng, 4);
    mola::VoxelStatsMap moved = src;
    moved.transform_map_left_multiply(aFrameChange());
    ASSERT_LT_(moved.size(), src.size());  // some source cells met

    mola::VoxelStatsMap dst(VOXEL);
    dst.merge_with(src, aFrameChange());
    ASSERT_EQUAL_(dst.scansInserted(), src.scansInserted());
    ASSERT_EQUAL_(dst.size(), moved.size());
    moved.visitAllCells(
        [&](const idx_t& idx, const mola::VoxelStatsMap::Cell& c)
        {
          const auto s0 = moved.cellStats(idx);
          const auto s1 = dst.cellStats(idx);
          ASSERT_(s1.has_value());
          ASSERT_EQUAL_(s1->points, c.points);
          ASSERT_EQUAL_(s1->scans, c.scans);
          ASSERT_NEAR_((s1->mean - s0->mean).norm(), 0.0, 1e-9);
        });
  }

  // Only maps of the same class and voxel size can be merged:
  const auto throws = [](const std::function<void()>& f)
  {
    try
    {
      f();
    }
    catch (const std::exception&)
    {
      return true;
    }
    return false;
  };
  mola::VoxelStatsMap other(2 * VOXEL);
  ASSERT_(throws([&]() { a.merge_with(other); }));
  ASSERT_(throws([&]() { a.merge_with(a); }));
  std::cout << "test_merge_with: OK\n";
}

/** Horizontal scan lines (rings) on the wall x = 10: ring k at height z_k, from
 *  y = -1 to 1.5, with 2 cm of range noise along x and 0.2 mm across the line. */
mrpt::maps::CPointsMap::Ptr wallScanLines(
    std::mt19937& rng, const std::vector<std::pair<uint16_t, double>>& ringHeights, bool withRings)
{
  std::normal_distribution<double> rangeNoise(0.0, 0.02);
  std::normal_distribution<double> lineNoise(0.0, 0.0002);
  auto                             gen = mrpt::maps::CGenericPointsMap::Create();
  if (withRings)
  {
    gen->registerField_uint16(mrpt::maps::CPointsMap::POINT_FIELD_RING_ID);
  }
  for (const auto& [ring, z] : ringHeights)
  {
    for (int i = 0; i < 1250; i++)
    {
      gen->insertPointFast(
          static_cast<float>(10.25 + rangeNoise(rng)), static_cast<float>(-1.0 + 0.002 * i),
          static_cast<float>(z + lineNoise(rng)));
      if (withRings)
      {
        gen->insertPointField_uint16(mrpt::maps::CPointsMap::POINT_FIELD_RING_ID, ring);
      }
    }
  }
  return gen;
}

// A cell fed by one scan line holds a line, which defines no normal: by
// default the plane test takes the direction of least noise (here vertical),
// and `drop` removes the cell. Clouds without rings, and cells with two rings,
// are not affected.
void test_low_support_policy()
{
  using Policy = mola::VoxelStatsMap::LowSupportPolicy;

  const std::vector<std::pair<uint16_t, double>> rings = {
      {3, -0.75}, {4, -0.25}, {5, 0.25}, {6, 0.75}, {7, 1.25}};
  const mrpt::math::TPoint3Df q(10.25f, 0.25f, 0.25f);  // cell of ring 5 only

  const auto withheld = [](const mola::VoxelStatsMap& m)
  {
    size_t n = 0;
    for (const auto& kv : m.cells())
    {
      n += kv.second.low_support_withheld ? 1 : 0;
    }
    return n;
  };

  const auto build = [&](Policy pol, bool withRings)
  {
    std::mt19937 rng(11);
    auto         m                         = mola::VoxelStatsMap::Create(VOXEL);
    m->insertionOptions.min_scans_active   = 1;
    m->insertionOptions.low_support_policy = pol;
    insert(*m, *wallScanLines(rng, rings, withRings));
    return m;
  };

  {
    const auto m = build(Policy::None, true);
    const auto c = m->nn_search_cell(q, false).cell;
    ASSERT_(c != nullptr);
    ASSERT_(c->model == mp2p_icp::CellModel::Plane);
    ASSERT_GT_(std::abs(c->normal.z), 0.9f);  // the noise-set normal
    ASSERT_EQUAL_(withheld(*m), 0U);
  }
  {
    const auto m = build(Policy::Drop, true);
    const auto r = m->nn_search_cell(q, false);
    ASSERT_(r.cell == nullptr);
    ASSERT_(r.supported);
    const size_t nWithheld = withheld(*m);
    ASSERT_GT_(nWithheld, 0U);

    // Still dropped after a serialization round trip (rings and policy kept):
    mrpt::io::CMemoryStream buf;
    auto                    arch = mrpt::serialization::archiveFrom(buf);
    arch << *m;
    buf.Seek(0);
    auto m2 = mola::VoxelStatsMap::Create();
    arch >> *m2;
    ASSERT_(m2->insertionOptions.low_support_policy == Policy::Drop);
    ASSERT_(m2->nn_search_cell(q, false).cell == nullptr);
    ASSERT_EQUAL_(withheld(*m2), nWithheld);

    // ... and offered again once the policy is off:
    m2->insertionOptions.low_support_policy = Policy::None;
    std::mt19937 rng(12);
    insert(*m2, *wallScanLines(rng, {{5, 0.25}}, true));
    ASSERT_(m2->nn_search_cell(q, false).cell != nullptr);
    ASSERT_LT_(withheld(*m2), nWithheld);  // refreshed cells are no longer counted
  }
  {
    // Without a ring field nothing changes:
    const auto m = build(Policy::Drop, false);
    const auto c = m->nn_search_cell(q, false).cell;
    ASSERT_(c != nullptr);
    ASSERT_(c->model == mp2p_icp::CellModel::Plane);
  }
  {
    // A cell that also holds points without rings is not judged by its rings,
    // and that survives a serialization round trip:
    auto m = build(Policy::Drop, true);
    ASSERT_(m->nn_search_cell(q, false).cell == nullptr);
    std::mt19937 rng(13);
    insert(*m, *wallScanLines(rng, {{0, 0.15}, {0, 0.35}}, false));
    ASSERT_(m->nn_search_cell(q, false).cell != nullptr);

    mrpt::io::CMemoryStream buf;
    auto                    arch = mrpt::serialization::archiveFrom(buf);
    arch << *m;
    buf.Seek(0);
    auto m2 = mola::VoxelStatsMap::Create();
    arch >> *m2;
    ASSERT_(m2->nn_search_cell(q, false).cell != nullptr);
  }
  {
    // Two rings in the cell: not a low-support cell.
    std::mt19937 rng(11);
    auto         m                         = mola::VoxelStatsMap::Create(VOXEL);
    m->insertionOptions.min_scans_active   = 1;
    m->insertionOptions.low_support_policy = Policy::Drop;
    insert(*m, *wallScanLines(rng, {{5, 0.15}, {6, 0.35}}, true));
    const auto c = m->nn_search_cell(q, false).cell;
    ASSERT_(c != nullptr);
    ASSERT_GT_(std::abs(c->normal.x), 0.99f);
  }
  std::cout << "test_low_support_policy: OK\n";
}

#if defined(MP2P_ICP_HAS_CELL_RINGS)
// The number of scan lines of each cell, as offered to matchers.
void test_ring_count()
{
  const mrpt::math::TPoint3Df q(10.25f, 0.25f, 0.25f);

  std::mt19937 rng(17);
  auto         m                       = mola::VoxelStatsMap::Create(VOXEL);
  m->insertionOptions.min_scans_active = 1;

  const auto rings = [&](const mola::VoxelStatsMap& map)
  {
    const auto* c = map.nn_search_cell(q, false).cell;
    ASSERT_(c != nullptr);
    return static_cast<int>(c->rings);
  };

  insert(*m, *wallScanLines(rng, {{5, 0.25}}, true));
  ASSERT_EQUAL_(rings(*m), 1);
  insert(*m, *wallScanLines(rng, {{5, 0.26}}, true));  // the same one again
  ASSERT_EQUAL_(rings(*m), 1);
  insert(*m, *wallScanLines(rng, {{6, 0.15}, {70, 0.35}}, true));
  ASSERT_EQUAL_(rings(*m), 3);

  // It survives a serialization round trip:
  mrpt::io::CMemoryStream buf;
  auto                    arch = mrpt::serialization::archiveFrom(buf);
  arch << *m;
  buf.Seek(0);
  auto m2 = mola::VoxelStatsMap::Create();
  arch >> *m2;
  ASSERT_EQUAL_(rings(*m2), 3);

  // Two maps merged hold the scan lines of both, each one counted once:
  auto other                               = mola::VoxelStatsMap::Create(VOXEL);
  other->insertionOptions.min_scans_active = 1;
  insert(*other, *wallScanLines(rng, {{6, 0.15}, {90, 0.35}}, true));
  ASSERT_EQUAL_(rings(*other), 2);
  m2->merge_with(*other);
  ASSERT_EQUAL_(rings(*m2), 4);

  // ... and an unknown number of them if one held points without a ring id:
  auto unringed                               = mola::VoxelStatsMap::Create(VOXEL);
  unringed->insertionOptions.min_scans_active = 1;
  insert(*unringed, *wallScanLines(rng, {{0, 0.25}}, false));
  m2->merge_with(*unringed);
  ASSERT_EQUAL_(rings(*m2), 0);

  // Unknown once the cell holds points without a ring id:
  insert(*m, *wallScanLines(rng, {{0, 0.25}}, false));
  ASSERT_EQUAL_(rings(*m), 0);

  std::cout << "test_ring_count: OK\n";
}
#endif
// Every field of every cell is the same in both maps, visited in the same order.
void checkSameCells(const mola::VoxelStatsMap& a, const mola::VoxelStatsMap& b)
{
  ASSERT_EQUAL_(a.size(), b.size());
  ASSERT_EQUAL_(a.scansInserted(), b.scansInserted());
  auto itB = b.cells().begin();
  for (const auto& [idx, ca] : a.cells())
  {
    const auto [idxB, cb] = *itB;
    ++itB;
    ASSERT_(idx == idxB);
    for (int i = 0; i < 3; i++)
    {
      ASSERT_EQUAL_(ca.mean[i], cb.mean[i]);
      ASSERT_EQUAL_(ca.rep[i], cb.rep[i]);
    }
    for (int i = 0; i < 6; i++)
    {
      ASSERT_EQUAL_(ca.scatter[i], cb.scatter[i]);
      ASSERT_EQUAL_(ca.ref.cov[i], cb.ref.cov[i]);
    }
    ASSERT_EQUAL_(ca.w_sum, cb.w_sum);
    ASSERT_EQUAL_(ca.w2_sum, cb.w2_sum);
    ASSERT_EQUAL_(ca.points, cb.points);
    ASSERT_EQUAL_(ca.scans, cb.scans);
    ASSERT_EQUAL_(ca.rep_d2, cb.rep_d2);
    ASSERT_EQUAL_(ca.dirty, cb.dirty);
    ASSERT_EQUAL_(ca.low_support_withheld, cb.low_support_withheld);
    ASSERT_EQUAL_(ca.unringed, cb.unringed);
    ASSERT_EQUAL_(ca.rings[0], cb.rings[0]);
    ASSERT_EQUAL_(ca.rings[1], cb.rings[1]);
    ASSERT_(ca.ref.model == cb.ref.model);
    ASSERT_(ca.ref.mean == cb.ref.mean);
    ASSERT_(ca.ref.normal == cb.ref.normal);
    ASSERT_EQUAL_(ca.ref.thickness2, cb.ref.thickness2);
  }
}

// Nothing of a scan may be left in the working memory for the next ones: the
// outcome is that of a map that starts each insertion without any, as a copy does.
void test_scans_of_different_sizes()
{
  std::mt19937        rng(11);
  mola::VoxelStatsMap m(VOXEL);
  mola::VoxelStatsMap ref(VOXEL);
  m.insertionOptions.remove_cells_farther_than   = 30.0;
  ref.insertionOptions.remove_cells_farther_than = 30.0;

  const std::vector<size_t> sizes = {200, 30000, 0, 1, 500, 20000, 300, 40000, 10, 0, 1000};
  for (size_t k = 0; k < 3 * sizes.size(); k++)
  {
    const Eigen::Vector3d center(2.0 * static_cast<double>(k), 0, 0);
    const auto            pc = randomCloud(rng, sizes[k % sizes.size()], center, {8.0, 8.0, 1.0});
    if (k % 4 == 0)
    {
      pc->insertPointFast(std::numeric_limits<float>::quiet_NaN(), 0, 0);  // not indexable
    }
    const mrpt::math::TPoint3D robot(center.x(), center.y(), center.z());

    m.insertScan(*pc, mrpt::poses::CPose3D::Identity(), robot);

    mola::VoxelStatsMap copy = ref;
    copy.insertScan(*pc, mrpt::poses::CPose3D::Identity(), robot);
    ref = copy;

    checkSameCells(m, ref);
  }
  ASSERT_GT_(m.size(), 100U);
  std::cout << "test_scans_of_different_sizes: OK\n";
}

// Copies are independent of the original map, also while scans go into both at
// once, and a map can be used after being moved from.
void test_copies_and_moves_in_use()
{
  std::mt19937        rng(12);
  mola::VoxelStatsMap a(VOXEL);
  for (int k = 0; k < 3; k++)
  {
    insert(a, *randomCloud(rng, 5000, {0, 0, 0}, {5.0, 5.0, 1.0}));
  }
  mola::VoxelStatsMap b = a;
  mola::VoxelStatsMap c(VOXEL);
  c = a;

  std::vector<mrpt::maps::CSimplePointsMap::Ptr> scans;
  for (int k = 0; k < 20; k++)
  {
    scans.push_back(randomCloud(rng, 5000, {0.5 * k, 0, 0}, {5.0, 5.0, 1.0}));
  }
  const auto insertAll = [&scans](mola::VoxelStatsMap& m)
  {
    for (const auto& scan : scans)
    {
      insert(m, *scan);
    }
  };
  std::thread threadA([&] { insertAll(a); });
  std::thread threadB([&] { insertAll(b); });
  threadA.join();
  threadB.join();
  insertAll(c);
  checkSameCells(a, b);
  checkSameCells(a, c);

  mola::VoxelStatsMap moved = std::move(a);
  checkSameCells(moved, b);
  a = mola::VoxelStatsMap(VOXEL);
  insertAll(a);
  mola::VoxelStatsMap fresh(VOXEL);
  insertAll(fresh);
  checkSameCells(a, fresh);

  insert(moved, *scans.front());
  insert(b, *scans.front());
  checkSameCells(moved, b);
  std::cout << "test_copies_and_moves_in_use: OK\n";
}
}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
  try
  {
    test_stats_vs_brute_force();
    test_equal_weight_per_scan();
    test_model_selection();
    test_maturity();
    test_neighbor_fallback();
    test_observation_pruning_serialization();
    test_pruning_vs_brute_force();
    test_pruning_by_count_vs_brute_force();
    test_max_scans_per_cell();
    test_limits_and_guards();
    test_frame_change_is_the_moved_union();
    test_frame_change_keeps_models();
    test_identity_frame_change();
    test_frame_change_out_of_range();
    test_merge_with();
    test_low_support_policy();
    test_scans_of_different_sizes();
    test_copies_and_moves_in_use();
#if defined(MP2P_ICP_HAS_CELL_RINGS)
    test_ring_count();
#endif
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << mrpt::exception_to_str(e) << "\n";
    return 1;
  }
}
