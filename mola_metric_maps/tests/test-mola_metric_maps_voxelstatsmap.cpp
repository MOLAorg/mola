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
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/serialization/CArchive.h>

#include <Eigen/Dense>
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <random>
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
    test_max_scans_per_cell();
    test_limits_and_guards();
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << mrpt::exception_to_str(e) << "\n";
    return 1;
  }
}
