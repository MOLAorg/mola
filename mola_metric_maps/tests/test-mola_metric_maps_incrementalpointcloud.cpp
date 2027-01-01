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
 * @file   test-mola_metric_maps_incrementalpointcloud.cpp
 * @brief  Test the incremental (self-balancing k-d tree) point cloud map
 * @author Jose Luis Blanco Claraco
 * @date   Jul 25, 2026
 */

#include <mola_metric_maps/IncrementalPointCloud.h>
#include <mp2p_icp/MetricMapMergeCapable.h>
#include <mrpt/config/CConfigFileMemory.h>
#include <mrpt/io/CFileInputStream.h>
#include <mrpt/io/CFileOutputStream.h>
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CObservationRotatingScan.h>
#include <mrpt/poses/CPose2D.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/random/RandomGenerators.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/system/filesystem.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

namespace
{
mrpt::random::CRandomGenerator rng;

/// Points uniformly spread in a cube of the given half side around `center`.
mrpt::maps::CSimplePointsMap::Ptr randomCloud(
    size_t n, const mrpt::math::TPoint3Df& center, double halfSide)
{
  auto pts = mrpt::maps::CSimplePointsMap::Create();
  pts->reserve(n);
  for (size_t i = 0; i < n; i++)
  {
    pts->insertPointFast(
        static_cast<float>(center.x + rng.drawUniform(-halfSide, halfSide)),
        static_cast<float>(center.y + rng.drawUniform(-halfSide, halfSide)),
        static_cast<float>(center.z + rng.drawUniform(-halfSide, halfSide)));
  }
  pts->mark_as_modified();
  return pts;
}

/// An independent (MRPT static k-d tree) view of the live points, used as oracle.
mrpt::maps::CSimplePointsMap::Ptr bruteForceReference(const mola::IncrementalPointCloud& map)
{
  const auto live = map.liveCompactedCopy();

  auto ref = mrpt::maps::CSimplePointsMap::Create();
  ref->reserve(live->size());
  for (size_t i = 0; i < live->size(); i++)
  {
    float x = 0;
    float y = 0;
    float z = 0;
    live->getPointFast(i, x, y, z);
    ref->insertPointFast(x, y, z);
  }
  ref->mark_as_modified();
  return ref;
}

void insertPoints(mola::IncrementalPointCloud& map, const mrpt::maps::CSimplePointsMap& pts)
{
  for (size_t i = 0; i < pts.size(); i++)
  {
    float x = 0;
    float y = 0;
    float z = 0;
    pts.getPointFast(i, x, y, z);
    map.insertPoint(x, y, z);
  }
}

// -------------------------------------------------------------------------
/// Checks the single, k-NN and radius searches of `map` at `q` against `ref`.
void checkQueryAgainstReference(
    const mola::IncrementalPointCloud& map, const mrpt::maps::CSimplePointsMap& ref,
    const mrpt::math::TPoint3Df& q, float radiusSqr, size_t knn = 5)
{
  // Relative beyond 1, for queries far from the map:
  const auto tol = [](float d) { return 1e-4f * std::max(1.0f, d); };

  // 1) single NN
  {
    mrpt::math::TPoint3Df p;
    float                 d  = 0;
    uint64_t              id = 0;
    const bool            ok = map.nn_single_search(q, p, d, id);
    mrpt::math::TPoint3Df gt_p;
    float                 gt_d  = 0;
    uint64_t              gt_id = 0;
    const bool            gt_ok = ref.nn_single_search(q, gt_p, gt_d, gt_id);

    ASSERT_EQUAL_(ok, gt_ok);
    if (!ok) return;

    ASSERT_NEAR_(d, gt_d, tol(gt_d));

    // The returned index must address the live point in our own storage:
    float sx = 0;
    float sy = 0;
    float sz = 0;
    map.getPointFast(id, sx, sy, sz);
    ASSERT_NEAR_(sx, p.x, 1e-6f);
    ASSERT_NEAR_(sy, p.y, 1e-6f);
    ASSERT_NEAR_(sz, p.z, 1e-6f);
  }

  // 2) k-NN
  {
    std::vector<mrpt::math::TPoint3Df> res;
    std::vector<float>                 dists;
    std::vector<uint64_t>              ids;
    map.nn_multiple_search(q, knn, res, dists, ids);

    std::vector<mrpt::math::TPoint3Df> gt_res;
    std::vector<float>                 gt_dists;
    std::vector<uint64_t>              gt_ids;
    ref.nn_multiple_search(q, knn, gt_res, gt_dists, gt_ids);

    ASSERT_EQUAL_(res.size(), gt_res.size());
    for (size_t k = 0; k < res.size(); k++)
    {
      ASSERT_NEAR_(dists[k], gt_dists[k], tol(gt_dists[k]));
    }
  }

  // 3) radius search (unlimited count): same set of neighbors
  {
    std::vector<mrpt::math::TPoint3Df> res;
    std::vector<float>                 dists;
    std::vector<uint64_t>              ids;
    map.nn_radius_search(q, radiusSqr, res, dists, ids, 0 /*maxPoints*/);

    std::vector<mrpt::math::TPoint3Df> gt_res;
    std::vector<float>                 gt_dists;
    std::vector<uint64_t>              gt_ids;
    ref.nn_radius_search(q, radiusSqr, gt_res, gt_dists, gt_ids, 0 /*maxPoints*/);

    ASSERT_EQUAL_(res.size(), gt_res.size());

    std::sort(dists.begin(), dists.end());
    std::sort(gt_dists.begin(), gt_dists.end());
    for (size_t k = 0; k < dists.size(); k++)
    {
      ASSERT_NEAR_(dists[k], gt_dists[k], tol(gt_dists[k]));
    }
  }
}

/// Selects the spatial index (a structural option, applied by compact()).
void useIndex(mola::IncrementalPointCloud& map, mola::PointIndexType type, bool async = false)
{
  map.creationOptions.index_type    = type;
  map.creationOptions.async_rebuild = async;
  map.compact();
}

const char* indexName(mola::PointIndexType type, bool async)
{
  if (type == mola::PointIndexType::VoxelHash)
  {
    return "voxel hash";
  }
  return async ? "k-d tree, background rebuilds" : "k-d tree";
}

// -------------------------------------------------------------------------
void test_queries_against_brute_force(mola::PointIndexType type, bool async)
{
  std::cout << "[brute force] " << indexName(type, async) << "\n";

  mola::IncrementalPointCloud map;
  useIndex(map, type, async);
  ASSERT_(map.isEmpty());

  // A first batch, then a trim, then a second batch: the index must be correct
  // across recycled slots and tombstones.
  insertPoints(map, *randomCloud(2000, {0, 0, 0}, 20.0));
  ASSERT_EQUAL_(map.livePointCount(), 2000UL);
  ASSERT_(!map.isEmpty());

  map.keepOnlyPointsNear({5.0f, 0.0f, 0.0f}, 10.0);
  ASSERT_(map.livePointCount() < 2000);

  insertPoints(map, *randomCloud(2000, {5, 0, 0}, 12.0));

  const auto ref = bruteForceReference(map);
  ASSERT_EQUAL_(map.livePointCount(), ref->size());

  for (size_t trial = 0; trial < 200; trial++)
  {
    const mrpt::math::TPoint3Df q = {
        static_cast<float>(rng.drawUniform(-20.0, 20.0)),
        static_cast<float>(rng.drawUniform(-20.0, 20.0)),
        static_cast<float>(rng.drawUniform(-20.0, 20.0))};

    checkQueryAgainstReference(map, *ref, q, 4.0f);

    // Numbers of neighbors around the sizes at which an index may switch methods:
    constexpr std::array<size_t, 6> KNNS = {1, 8, 9, 64, 65, 150};
    checkQueryAgainstReference(map, *ref, q, 4.0f, KNNS[trial % KNNS.size()]);
  }
}

// -------------------------------------------------------------------------
// A trim that cuts voxels with many points leaves them partly empty: the points
// removed must not be found any more, nor those of a slot used again.
void test_partly_emptied_voxels(mola::PointIndexType type, bool async)
{
  std::cout << "[partly emptied voxels] " << indexName(type, async) << "\n";

  mola::IncrementalPointCloud map;
  useIndex(map, type, async);

  // About 80 points per cubic meter:
  insertPoints(map, *randomCloud(10000, {0, 0, 0}, 2.5));

  for (const double halfSide : {1.7, 1.3, 0.6})
  {
    map.keepOnlyPointsNear({0.1f, 0.2f, -0.1f}, halfSide);
    for (int pass = 0; pass < 2; pass++)
    {
      const auto ref = bruteForceReference(map);
      ASSERT_EQUAL_(map.livePointCount(), ref->size());
      for (size_t trial = 0; trial < 200; trial++)
      {
        const mrpt::math::TPoint3Df q = {
            static_cast<float>(rng.drawUniform(-2.5, 2.5)),
            static_cast<float>(rng.drawUniform(-2.5, 2.5)),
            static_cast<float>(rng.drawUniform(-2.5, 2.5))};
        checkQueryAgainstReference(map, *ref, q, 0.25f, 12);
      }
      // Again, once some of the free slots are in use:
      insertPoints(map, *randomCloud(300, {0, 0, 0}, 2.0));
    }
  }
}

// -------------------------------------------------------------------------
using point_list_t = std::vector<std::array<float, 3>>;

/// What IncrementalPointCloud::keepOnlyPointsNear() must do, with a plain loop.
void keepOnlyPointsNear(point_list_t& pts, const mrpt::math::TPoint3Df& center, float halfSide)
{
  const auto isOut = [&](const std::array<float, 3>& p)
  {
    return p[0] < center.x - halfSide || p[0] > center.x + halfSide || p[1] < center.y - halfSide ||
           p[1] > center.y + halfSide || p[2] < center.z - halfSide || p[2] > center.z + halfSide;
  };
  pts.erase(std::remove_if(pts.begin(), pts.end(), isOut), pts.end());
}

// A window that follows a robot on both sides of the origin: after each trim, the
// points left are those that a plain loop keeps, and only them are found.
void test_moving_window_against_reference(mola::PointIndexType type)
{
  std::cout << "[moving window] " << indexName(type, false) << "\n";

  constexpr float HALF_SIDE = 15.0f;

  mola::IncrementalPointCloud map;
  useIndex(map, type);

  point_list_t expected;
  size_t       removed = 0;
  for (int k = 0; k < 40; k++)
  {
    const auto                  dk = static_cast<float>(k);
    const mrpt::math::TPoint3Df robot(-50.0f + 2.7f * dk, 30.0f - 1.9f * dk, 0.1f * dk);

    // Now and then, jumps that leave few points, or none:
    if (k % 13 == 12)
    {
      const mrpt::math::TPoint3Df away(robot.x + (k == 12 ? 25.0f : 500.0f), robot.y, robot.z);
      map.keepOnlyPointsNear(away, HALF_SIDE);
      keepOnlyPointsNear(expected, away, HALF_SIDE);
      ASSERT_EQUAL_(map.livePointCount(), expected.size());
    }

    const auto cloud = randomCloud(1500, robot, 20.0);
    insertPoints(map, *cloud);
    for (size_t i = 0; i < cloud->size(); i++)
    {
      std::array<float, 3> p = {};
      cloud->getPointFast(i, p[0], p[1], p[2]);
      expected.push_back(p);
    }

    const size_t before = expected.size();
    map.keepOnlyPointsNear(robot, HALF_SIDE);
    keepOnlyPointsNear(expected, robot, HALF_SIDE);
    removed += before - expected.size();

    const auto   ref = bruteForceReference(map);
    point_list_t live(ref->size());
    for (size_t i = 0; i < ref->size(); i++)
    {
      ref->getPointFast(i, live[i][0], live[i][1], live[i][2]);
    }
    std::sort(live.begin(), live.end());
    std::sort(expected.begin(), expected.end());
    ASSERT_(live == expected);

    for (int trial = 0; trial < 20; trial++)
    {
      // Some of them out of the window, whose closest point is many voxels away:
      const mrpt::math::TPoint3Df q = {
          robot.x + static_cast<float>(rng.drawUniform(-30.0, 30.0)),
          robot.y + static_cast<float>(rng.drawUniform(-30.0, 30.0)),
          robot.z + static_cast<float>(rng.drawUniform(-30.0, 30.0))};
      checkQueryAgainstReference(map, *ref, q, 9.0f, 20);
    }
  }
  ASSERT_GT_(removed, 1000UL);
}

// -------------------------------------------------------------------------
// The reserved room changes nothing but the capacity: same points in the same slots.
void test_reserve_points_same_map(mola::PointIndexType type)
{
  std::cout << "[reserve_points] " << indexName(type, false) << "\n";

  constexpr uint64_t RESERVED = 5000000;

  mola::IncrementalPointCloud a;
  mola::IncrementalPointCloud b;
  b.creationOptions.reserve_points = RESERVED;
  for (auto* m : {&a, &b})
  {
    m->creationOptions.remove_points_farther_than  = 15.0;
    m->creationOptions.min_distance_between_points = 0.05;
    useIndex(*m, type);
  }
  ASSERT_GE_(b.getPointsBufferRef_x().capacity(), RESERVED);
  const auto* storage = b.getPointsBufferRef_x().data();

  for (int k = 0; k < 20; k++)
  {
    mrpt::obs::CObservationPointCloud obs;
    obs.pointcloud = randomCloud(2000, {0, 0, 0}, 20.0);
    const mrpt::poses::CPose3D pose(3.0 * k, 0, 0, 0.1 * k, 0, 0);
    a.insertObservation(obs, pose);
    b.insertObservation(obs, pose);

    ASSERT_EQUAL_(a.size(), b.size());
    for (size_t i = 0; i < a.size(); i++)
    {
      const float xa = a.getPointsBufferRef_x()[i];
      const float xb = b.getPointsBufferRef_x()[i];
      ASSERT_(xa == xb || (std::isnan(xa) && std::isnan(xb)));
    }
  }
  ASSERT_(b.getPointsBufferRef_x().data() == storage);
}

// -------------------------------------------------------------------------
void test_bounded_memory_under_churn()
{
  mola::IncrementalPointCloud map;
  map.creationOptions.remove_points_farther_than = 15.0;

  constexpr size_t nFrames     = 120;
  constexpr size_t ptsPerFrame = 500;

  auto obs        = mrpt::obs::CObservationPointCloud::Create();
  obs->sensorPose = mrpt::poses::CPose3D::Identity();

  for (size_t f = 0; f < nFrames; f++)
  {
    // The sensor sweeps along +x, one meter per frame:
    const auto robotPose =
        mrpt::poses::CPose3D::FromXYZYawPitchRoll(static_cast<double>(f), 0, 0, 0, 0, 0);

    obs->pointcloud = randomCloud(ptsPerFrame, {0, 0, 0}, 5.0);

    map.insertObservation(*obs, robotPose);
  }

  const size_t totalInserted = nFrames * ptsPerFrame;

  std::cout << "[churn] storage=" << map.size() << " live=" << map.livePointCount()
            << " free slots=" << map.recyclableSlotCount() << " total inserted=" << totalInserted
            << "\n";

  ASSERT_(map.livePointCount() > 0);
  ASSERT_(map.livePointCount() <= map.size());

  // Slot recycling must keep the storage bounded by the sliding window instead
  // of growing with the total number of inserted points.
  ASSERT_LT_(map.size(), totalInserted / 2);

  // Every *live* point is still inside the keep cube around the last robot
  // pose (note map.boundingBox() is only a conservative superset, since the
  // not-yet-reclaimed tombstones also contribute to it).
  const auto bb = map.liveCompactedCopy()->boundingBox();
  ASSERT_GT_(bb.min.x, static_cast<float>(nFrames - 1) - 15.1f);
  ASSERT_LT_(bb.max.x, static_cast<float>(nFrames - 1) + 15.1f);

  // A generic copy through the inherited CPointsMap storage (this is how
  // mola_lidar_odometry copies map layers out for publishing) must NOT
  // resurrect evicted points: reclaimed slots are blanked, so it can only pick
  // up live points plus the bounded set of not-yet-reclaimed tombstones.
  {
    mola::IncrementalPointCloud rawCopy;
    rawCopy.insertAnotherMap(&map, mrpt::poses::CPose3D::Identity());

    std::cout << "[churn] raw insertAnotherMap copy=" << rawCopy.size() << " (live was "
              << map.livePointCount() << ")\n";

    ASSERT_GE_(rawCopy.size(), map.livePointCount());
    // Anything much beyond the live set would be stale geometry showing up in
    // the published/visualized map:
    ASSERT_LT_(rawCopy.size(), map.livePointCount() * 6 / 5);

    // Points tombstoned but not reclaimed yet do keep their coordinates, so
    // the copy may reach slightly past the keep cube. What it must never
    // contain is geometry from the beginning of the run: that would mean
    // reclaimed slots are still holding their evicted point.
    const auto rawBb = rawCopy.boundingBox();
    ASSERT_GT_(rawBb.min.x, static_cast<float>(nFrames) * 0.5f);
  }

  // ... and compacting must drop exactly the tombstoned slots:
  map.compact();
  ASSERT_EQUAL_(map.size(), map.livePointCount());
  ASSERT_EQUAL_(map.recyclableSlotCount(), 0UL);
}

// -------------------------------------------------------------------------
void test_serialization_and_copy()
{
  mola::IncrementalPointCloud map;
  map.creationOptions.remove_points_farther_than = 7.0;
  map.creationOptions.k_correspondences_for_cov  = 12;

  insertPoints(map, *randomCloud(3000, {0, 0, 0}, 20.0));
  map.keepOnlyPointsNear({0, 0, 0}, 8.0);

  const size_t nLive = map.livePointCount();
  ASSERT_(nLive > 0);
  ASSERT_(nLive < 3000);

  const auto lambdaSameContents = [&](const mola::IncrementalPointCloud& other)
  {
    ASSERT_EQUAL_(other.livePointCount(), nLive);
    // A deserialized/copied map is compacted, so there is nothing tombstoned:
    ASSERT_EQUAL_(other.size(), nLive);
    ASSERT_EQUAL_(other.creationOptions.k_correspondences_for_cov, 12U);
    ASSERT_NEAR_(other.creationOptions.remove_points_farther_than, 7.0, 1e-9);

    for (size_t trial = 0; trial < 100; trial++)
    {
      const mrpt::math::TPoint3Df q = {
          static_cast<float>(rng.drawUniform(-10.0, 10.0)),
          static_cast<float>(rng.drawUniform(-10.0, 10.0)),
          static_cast<float>(rng.drawUniform(-10.0, 10.0))};

      mrpt::math::TPoint3Df p1;
      mrpt::math::TPoint3Df p2;
      float                 d1 = 0;
      float                 d2 = 0;
      uint64_t              i1 = 0;
      uint64_t              i2 = 0;

      ASSERT_(map.nn_single_search(q, p1, d1, i1));
      ASSERT_(other.nn_single_search(q, p2, d2, i2));
      ASSERT_NEAR_(d1, d2, 1e-5f);
      ASSERT_NEAR_(p1.x, p2.x, 1e-5f);
      ASSERT_NEAR_(p1.y, p2.y, 1e-5f);
      ASSERT_NEAR_(p1.z, p2.z, 1e-5f);
    }
  };

  // Copy:
  {
    const mola::IncrementalPointCloud copy = map;
    lambdaSameContents(copy);
  }

  // Serialization round trip:
  {
    mrpt::io::CMemoryStream buf;
    auto                    arch = mrpt::serialization::archiveFrom(buf);
    arch << map;

    buf.Seek(0);
    mola::IncrementalPointCloud restored;
    arch >> restored;

    lambdaSameContents(restored);
  }
}

// -------------------------------------------------------------------------
void test_cov2cov()
{
  // A locally-planar surface, so the plane-regularized covariances are well
  // defined:
  auto surface = mrpt::maps::CSimplePointsMap::Create();
  for (int ix = -30; ix <= 30; ix++)
  {
    for (int iy = -30; iy <= 30; iy++)
    {
      surface->insertPointFast(
          static_cast<float>(ix * 0.2), static_cast<float>(iy * 0.2),
          static_cast<float>(rng.drawGaussian1D(0, 0.005)));
    }
  }
  surface->mark_as_modified();

  mola::IncrementalPointCloud global;
  insertPoints(global, *surface);

  // The local map holds the very same points, but expressed in a frame such
  // that composing them with `localPose` lands exactly on the global ones.
  const auto localPose =
      mrpt::poses::CPose3D::FromXYZYawPitchRoll(1.0, -0.5, 0.2, 0.15, 0.02, -0.03);
  const auto localPoseInv = mrpt::poses::CPose3D::Identity() - localPose;

  mola::IncrementalPointCloud local;
  for (size_t i = 0; i < surface->size(); i++)
  {
    float x = 0;
    float y = 0;
    float z = 0;
    surface->getPointFast(i, x, y, z);
    const auto pl = localPoseInv.composePoint(mrpt::math::TPoint3D(x, y, z));
    local.insertPoint(static_cast<float>(pl.x), static_cast<float>(pl.y), static_cast<float>(pl.z));
  }

  ASSERT_EQUAL_(global.point_count(), surface->size());
  ASSERT_EQUAL_(local.point_count(), surface->size());

  mp2p_icp::MatchedPointWithCovList pairings;
  global.nn_search_cov2cov(local, localPose, 0.5f /*max search distance*/, pairings);

  ASSERT_EQUAL_(pairings.size(), surface->size());

  for (const auto& p : pairings)
  {
    // Each local point, once composed, must land on its own global twin:
    const auto lg = localPose.composePoint(mrpt::math::TPoint3D(p.local.x, p.local.y, p.local.z));
    ASSERT_NEAR_(lg.x, p.global.x, 1e-4);
    ASSERT_NEAR_(lg.y, p.global.y, 1e-4);
    ASSERT_NEAR_(lg.z, p.global.z, 1e-4);

    // The GICP weight must be a usable, finite matrix:
    for (int r = 0; r < 3; r++)
    {
      for (int c = 0; c < 3; c++)
      {
        ASSERT_(std::isfinite(p.cov_inv(r, c)));
      }
      ASSERT_GT_(p.cov_inv(r, r), .0f);
    }
  }
}

// -------------------------------------------------------------------------
// Pairings must come back in a canonical order, every run. The parallel path
// accumulates into thread-local vectors and merges them in an unspecified
// order, and the snapshot of live local points is in k-d tree traversal order
// rather than in slot order, so neither path was canonical on its own. The
// resulting permutation reaches the solver's summation order and therefore the
// optimized pose. Ascending local_idx is asserted because it is a total order
// on a unique key, which also pins the parallel and sequential paths together.
void test_pairing_order_is_canonical()
{
  // Big enough that TBB really splits the range across workers: on a small
  // cloud the defect this guards against does not show up at all.
  auto surface = mrpt::maps::CSimplePointsMap::Create();
  for (int ix = -100; ix <= 100; ix++)
  {
    for (int iy = -100; iy <= 100; iy++)
    {
      surface->insertPointFast(
          static_cast<float>(ix * 0.1), static_cast<float>(iy * 0.1),
          static_cast<float>(rng.drawGaussian1D(0, 0.005)));
    }
  }
  surface->mark_as_modified();

  mola::IncrementalPointCloud global;
  insertPoints(global, *surface);

  mola::IncrementalPointCloud local;
  insertPoints(local, *surface);

  // Tombstones make the tree's traversal order diverge from slot order, which
  // is the case the sort has to survive:
  local.keepOnlyPointsNear({0, 0, 0}, 8.0);

  std::vector<uint32_t> reference;
  for (int pass = 0; pass < 4; pass++)
  {
    mp2p_icp::MatchedPointWithCovList pairings;
    global.nn_search_cov2cov(
        local, mrpt::poses::CPose3D::Identity(), 0.5f /*max search distance*/, pairings);
    ASSERT_(!pairings.empty());

    std::vector<uint32_t> order;
    order.reserve(pairings.size());
    for (const auto& p : pairings) order.push_back(static_cast<uint32_t>(p.local_idx));

    ASSERTMSG_(
        std::is_sorted(order.begin(), order.end()),
        "Pairings are not in canonical (ascending local_idx) order");

    if (pass == 0)
      reference = order;
    else
      ASSERTMSG_(order == reference, "Pairing order differs between identical calls");
  }
}

// -------------------------------------------------------------------------
// creationOptions.min_distance_between_points: an inserted point closer than
// that to an existing one is dropped, the rest of the batch is kept.
void test_min_distance_between_points()
{
  const auto makeObs = [](double dx)
  {
    auto pc = mrpt::maps::CSimplePointsMap::Create();
    for (int ix = -10; ix <= 10; ix++)
    {
      for (int iy = -10; iy <= 10; iy++)
      {
        pc->insertPointFast(static_cast<float>(ix * 0.5 + dx), static_cast<float>(iy * 0.5), 0.f);
      }
    }
    pc->mark_as_modified();
    mrpt::obs::CObservationPointCloud obs;
    obs.pointcloud = pc;
    return obs;
  };
  const std::size_t nGrid = 21 * 21;

  for (const double minDist : {0.0, 0.1})
  {
    mola::IncrementalPointCloud map;
    map.creationOptions.min_distance_between_points = minDist;

    map.insertObservation(makeObs(0.0));
    ASSERT_EQUAL_(map.livePointCount(), nGrid);

    // Every point within 0.05 m of an existing one:
    map.insertObservation(makeObs(0.05));
    ASSERT_EQUAL_(map.livePointCount(), minDist > 0 ? nGrid : 2 * nGrid);

    // Every point farther than the threshold from the existing ones:
    map.insertObservation(makeObs(0.25));
    ASSERT_EQUAL_(map.livePointCount(), minDist > 0 ? 2 * nGrid : 3 * nGrid);

    // The kept points are the right ones, and indexed:
    float                 d  = 0;
    uint64_t              id = 0;
    mrpt::math::TPoint3Df nn;
    ASSERT_(map.nn_single_search({0.25f, 0.f, 0.f}, nn, d, id));
    ASSERT_NEAR_(d, 0.f, 1e-6f);
    if (minDist > 0)
    {
      ASSERT_(map.nn_single_search({0.05f, 0.f, 0.f}, nn, d, id));
      ASSERT_NEAR_(nn.x, 0.f, 1e-6f);
    }
  }
}

// -------------------------------------------------------------------------
// The points kept, and their order, are those of a plain double loop: each new
// point is only compared with those of the previous insertions.
void test_min_distance_against_reference(mola::PointIndexType type)
{
  constexpr double MIN_DIST = 0.3;
  const auto       maxSqr   = static_cast<float>(MIN_DIST * MIN_DIST);

  mola::IncrementalPointCloud map;
  map.creationOptions.min_distance_between_points = MIN_DIST;
  useIndex(map, type);

  std::vector<mrpt::math::TPoint3Df> expected;
  std::size_t                        dropped = 0;

  for (int scan = 0; scan < 5; scan++)
  {
    mrpt::obs::CObservationPointCloud obs;
    obs.pointcloud = randomCloud(3000, {0.5f * static_cast<float>(scan), 0.f, 0.f}, 4.0);
    map.insertObservation(obs);

    const std::size_t previous = expected.size();
    for (std::size_t i = 0; i < obs.pointcloud->size(); i++)
    {
      mrpt::math::TPoint3Df p;
      obs.pointcloud->getPointFast(i, p.x, p.y, p.z);

      const bool isNear = std::any_of(
          expected.begin(), expected.begin() + static_cast<std::ptrdiff_t>(previous),
          [&](const mrpt::math::TPoint3Df& e) {
            return mrpt::square(e.x - p.x) + mrpt::square(e.y - p.y) + mrpt::square(e.z - p.z) <
                   maxSqr;
          });
      if (isNear)
      {
        dropped++;
      }
      else
      {
        expected.push_back(p);
      }
    }

    ASSERT_EQUAL_(map.livePointCount(), expected.size());
    ASSERT_EQUAL_(map.size(), expected.size());
    for (std::size_t i = 0; i < expected.size(); i++)
    {
      mrpt::math::TPoint3Df p;
      map.getPointFast(i, p.x, p.y, p.z);
      ASSERT_EQUAL_(p.x, expected[i].x);
      ASSERT_EQUAL_(p.y, expected[i].y);
      ASSERT_EQUAL_(p.z, expected[i].z);
    }
  }

  // Both cases must have happened often:
  ASSERT_GT_(dropped, 1000U);
  ASSERT_GT_(expected.size(), 4000U);
}

// -------------------------------------------------------------------------
// Compares NN query results between two maps expected to hold the same set of
// points (used by the k-d tree baking tests below).
void assertSameNNResults(
    const mola::IncrementalPointCloud& a, const mola::IncrementalPointCloud& b, size_t nTrials,
    double halfRange)
{
  ASSERT_EQUAL_(a.livePointCount(), b.livePointCount());
  for (size_t trial = 0; trial < nTrials; trial++)
  {
    const mrpt::math::TPoint3Df q = {
        static_cast<float>(rng.drawUniform(-halfRange, halfRange)),
        static_cast<float>(rng.drawUniform(-halfRange, halfRange)),
        static_cast<float>(rng.drawUniform(-halfRange, halfRange))};

    mrpt::math::TPoint3Df pa;
    mrpt::math::TPoint3Df pb;
    float                 da  = 0;
    float                 db  = 0;
    uint64_t              ia  = 0;
    uint64_t              ib  = 0;
    const bool            oka = a.nn_single_search(q, pa, da, ia);
    const bool            okb = b.nn_single_search(q, pb, db, ib);
    ASSERT_EQUAL_(oka, okb);
    if (!oka) continue;
    ASSERT_NEAR_(da, db, 1e-4f);
    ASSERT_NEAR_(pa.x, pb.x, 1e-4f);
    ASSERT_NEAR_(pa.y, pb.y, 1e-4f);
    ASSERT_NEAR_(pa.z, pb.z, 1e-4f);
  }
}

// -------------------------------------------------------------------------
// Baking the k-d tree (creationOptions.serialize_kdtree=true) must produce a
// map that, once (de)serialized through memory, answers NN queries exactly
// like a map serialized without baking. This must hold whether or not this
// build was compiled against a nanoflann providing the incremental index's
// saveIndex()/loadIndex() (MOLA_METRIC_MAPS_HAS_INCREMENTAL_KDTREE_BAKE): the
// option is a documented no-op when unavailable, not a correctness hazard.
void test_kdtree_bake_roundtrip_memory()
{
  mola::IncrementalPointCloud map;
  map.creationOptions.serialize_kdtree = true;
  useIndex(map, mola::PointIndexType::KDTree);  // the only one baking applies to

  insertPoints(map, *randomCloud(4000, {0, 0, 0}, 15.0));
  map.keepOnlyPointsNear({0, 0, 0}, 9.0);  // introduce tombstones before baking
  ASSERT_(map.livePointCount() > 0);
  ASSERT_(map.livePointCount() < 4000);

  mrpt::io::CMemoryStream buf;
  auto                    arch = mrpt::serialization::archiveFrom(buf);
  arch << map;

  buf.Seek(0);
  mola::IncrementalPointCloud loaded;
  arch >> loaded;

  ASSERT_EQUAL_(loaded.livePointCount(), map.livePointCount());
  ASSERT_EQUAL_(loaded.size(), loaded.livePointCount());  // deserialized: always compacted
  ASSERT_(loaded.creationOptions.serialize_kdtree);

  assertSameNNResults(map, loaded, 200, 15.0);

#if defined(MOLA_METRIC_MAPS_HAS_INCREMENTAL_KDTREE_BAKE)
  // Positive check that baking actually wrote something: the same map
  // serialized without the option must yield a strictly smaller stream.
  {
    mola::IncrementalPointCloud noBake      = map;
    noBake.creationOptions.serialize_kdtree = false;

    mrpt::io::CMemoryStream bufNoBake;
    auto                    archNoBake = mrpt::serialization::archiveFrom(bufNoBake);
    archNoBake << noBake;

    ASSERT_GT_(buf.getTotalBytesCount(), bufNoBake.getTotalBytesCount());
  }
#endif
}

// -------------------------------------------------------------------------
// Former versions could save a map with NaN coordinates, and a k-d tree built
// with them. Those points are left out on load, and the tree is built again.
void test_load_kdtree_baked_with_nan()
{
  constexpr float       MARK       = 12.34567f;  // to find it in the stream
  constexpr float       NaN        = std::numeric_limits<float>::quiet_NaN();
  constexpr size_t      NUM_POINTS = 2000;
  mrpt::math::TPoint3Df p;

  const auto valid = randomCloud(NUM_POINTS, {0, 0, 0}, 5.0);

  mola::IncrementalPointCloud map;
  map.creationOptions.serialize_kdtree = true;
  useIndex(map, mola::PointIndexType::KDTree);
  mola::IncrementalPointCloud expected;
  useIndex(expected, mola::PointIndexType::KDTree);
  for (size_t i = 0; i < NUM_POINTS; i++)
  {
    valid->getPointFast(i, p.x, p.y, p.z);
    const bool isMarked = i % 10 == 3;
    map.insertPoint(p.x, isMarked ? MARK : p.y, p.z);
    if (!isMarked)
    {
      expected.insertPoint(p.x, p.y, p.z);
    }
  }

  mrpt::io::CMemoryStream buf;
  auto                    arch = mrpt::serialization::archiveFrom(buf);
  arch << map;

  auto*  data       = static_cast<uint8_t*>(buf.getRawBufferData());
  size_t numChanged = 0;
  for (size_t i = 0; i + sizeof(float) <= buf.getTotalBytesCount(); i++)
  {
    if (std::memcmp(data + i, &MARK, sizeof(float)) == 0)
    {
      std::memcpy(data + i, &NaN, sizeof(float));
      numChanged++;
    }
  }
  ASSERT_GE_(numChanged, NUM_POINTS / 10);

  buf.Seek(0);
  mola::IncrementalPointCloud loaded;
  arch >> loaded;
  ASSERT_EQUAL_(loaded.livePointCount(), expected.livePointCount());
  ASSERT_EQUAL_(loaded.size(), expected.livePointCount());
  assertSameNNResults(expected, loaded, 1000, 5.0);
}

// -------------------------------------------------------------------------
// Same as above, but through a real temporary file on disk (as the
// mm-ipc-bake-kdtree CLI tool does), and with the k-d tree parameters
// intentionally different between the baking map and the loaded one
// (async_rebuild toggled): a baked index must be usable under either live
// k-d tree configuration.
void test_kdtree_bake_roundtrip_file()
{
  mola::IncrementalPointCloud map;
  map.creationOptions.serialize_kdtree = true;
  useIndex(map, mola::PointIndexType::KDTree);  // the only one baking applies to
  map.creationOptions.async_rebuild = false;

  insertPoints(map, *randomCloud(3000, {2, -1, 0}, 12.0));

  const std::string tmpFile = mrpt::system::getTempFileName();
  {
    mrpt::io::CFileOutputStream fo(tmpFile);
    auto                        arch = mrpt::serialization::archiveFrom(fo);
    arch << map;
  }

  mola::IncrementalPointCloud loaded;
  loaded.creationOptions.async_rebuild = true;  // deliberately different from `map`
  {
    mrpt::io::CFileInputStream fi(tmpFile);
    auto                       arch = mrpt::serialization::archiveFrom(fi);
    arch >> loaded;
  }
  mrpt::system::deleteFile(tmpFile);

  ASSERT_EQUAL_(loaded.livePointCount(), map.livePointCount());
  assertSameNNResults(map, loaded, 200, 12.0);
}

// -------------------------------------------------------------------------
// A map loaded from a baked file must behave like any other map afterwards:
// clear() must reset it to empty and usable, and new insertions must be
// correctly reflected by subsequent queries (the k-d tree must not be left
// frozen in the state it was baked in).
void test_kdtree_bake_then_clear_and_reinsert()
{
  mola::IncrementalPointCloud map;
  map.creationOptions.serialize_kdtree = true;
  useIndex(map, mola::PointIndexType::KDTree);  // the only one baking applies to
  insertPoints(map, *randomCloud(1500, {0, 0, 0}, 10.0));

  mrpt::io::CMemoryStream buf;
  {
    auto arch = mrpt::serialization::archiveFrom(buf);
    arch << map;
  }
  buf.Seek(0);
  mola::IncrementalPointCloud loaded;
  {
    auto arch = mrpt::serialization::archiveFrom(buf);
    arch >> loaded;
  }
  ASSERT_(loaded.livePointCount() > 0);

  // Clearing a just-loaded (possibly baked-index) map must leave it empty and
  // in a state where the index can be rebuilt from scratch:
  loaded.clear();
  ASSERT_(loaded.isEmpty());
  ASSERT_EQUAL_(loaded.livePointCount(), 0UL);
  {
    mrpt::math::TPoint3Df p;
    float                 d  = 0;
    uint64_t              id = 0;
    ASSERT_(!loaded.nn_single_search({0, 0, 0}, p, d, id));
  }

  // Re-populating it afterwards must work exactly like a fresh map:
  insertPoints(loaded, *randomCloud(1200, {3, 3, 3}, 8.0));
  const auto ref = bruteForceReference(loaded);
  ASSERT_EQUAL_(loaded.livePointCount(), ref->size());

  for (size_t trial = 0; trial < 100; trial++)
  {
    const mrpt::math::TPoint3Df q = {
        static_cast<float>(rng.drawUniform(-5.0, 11.0)),
        static_cast<float>(rng.drawUniform(-5.0, 11.0)),
        static_cast<float>(rng.drawUniform(-5.0, 11.0))};
    mrpt::math::TPoint3Df p;
    mrpt::math::TPoint3Df gt_p;
    float                 d     = 0;
    float                 gt_d  = 0;
    uint64_t              id    = 0;
    uint64_t              gt_id = 0;
    const bool            ok    = loaded.nn_single_search(q, p, d, id);
    const bool            gt_ok = ref->nn_single_search(q, gt_p, gt_d, gt_id);
    ASSERT_EQUAL_(ok, gt_ok);
    if (ok) ASSERT_NEAR_(d, gt_d, 1e-4f);
  }
}

// -------------------------------------------------------------------------
// A map loaded from a baked file must also correctly absorb further
// modifications (insertions AND a box trim), not just fresh re-insertion
// after clear(): the loaded index must be a fully-functional, live index.
void test_kdtree_bake_then_modify()
{
  mola::IncrementalPointCloud map;
  map.creationOptions.serialize_kdtree = true;
  useIndex(map, mola::PointIndexType::KDTree);  // the only one baking applies to
  insertPoints(map, *randomCloud(2500, {0, 0, 0}, 12.0));

  mrpt::io::CMemoryStream buf;
  {
    auto arch = mrpt::serialization::archiveFrom(buf);
    arch << map;
  }
  buf.Seek(0);
  mola::IncrementalPointCloud loaded;
  {
    auto arch = mrpt::serialization::archiveFrom(buf);
    arch >> loaded;
  }
  const size_t nBaked = loaded.livePointCount();
  ASSERT_(nBaked > 0);

  // Insert more points on top of the baked index:
  insertPoints(loaded, *randomCloud(800, {6, 6, 0}, 5.0));
  ASSERT_EQUAL_(loaded.livePointCount(), nBaked + 800);

  // ... and trim a region, exercising removal on a baked-then-grown index:
  loaded.keepOnlyPointsNear({0, 0, 0}, 7.0);
  ASSERT_(loaded.livePointCount() > 0);
  ASSERT_(loaded.livePointCount() < nBaked + 800);

  const auto ref = bruteForceReference(loaded);
  ASSERT_EQUAL_(loaded.livePointCount(), ref->size());

  for (size_t trial = 0; trial < 150; trial++)
  {
    const mrpt::math::TPoint3Df q = {
        static_cast<float>(rng.drawUniform(-10.0, 10.0)),
        static_cast<float>(rng.drawUniform(-10.0, 10.0)),
        static_cast<float>(rng.drawUniform(-10.0, 10.0))};
    mrpt::math::TPoint3Df p;
    mrpt::math::TPoint3Df gt_p;
    float                 d     = 0;
    float                 gt_d  = 0;
    uint64_t              id    = 0;
    uint64_t              gt_id = 0;
    const bool            ok    = loaded.nn_single_search(q, p, d, id);
    const bool            gt_ok = ref->nn_single_search(q, gt_p, gt_d, gt_id);
    ASSERT_EQUAL_(ok, gt_ok);
    if (ok) ASSERT_NEAR_(d, gt_d, 1e-4f);
  }
}

// -------------------------------------------------------------------------
// serialize_kdtree=false (the default) must remain unaffected: no blob is
// written, and the loaded map is a plain, freshly-rebuilt index.
void test_kdtree_bake_disabled_by_default()
{
  mola::IncrementalPointCloud map;
  useIndex(map, mola::PointIndexType::KDTree);
  ASSERT_(!map.creationOptions.serialize_kdtree);
  insertPoints(map, *randomCloud(1000, {0, 0, 0}, 10.0));

  mrpt::io::CMemoryStream buf;
  {
    auto arch = mrpt::serialization::archiveFrom(buf);
    arch << map;
  }
  buf.Seek(0);
  mola::IncrementalPointCloud loaded;
  {
    auto arch = mrpt::serialization::archiveFrom(buf);
    arch >> loaded;
  }
  ASSERT_(!loaded.creationOptions.serialize_kdtree);
  assertSameNNResults(map, loaded, 100, 10.0);
}

// -------------------------------------------------------------------------
/// Compares NN queries of `map` against an independent, static-k-d-tree oracle.
void assertMatchesReference(
    const mola::IncrementalPointCloud& map, const mrpt::maps::CSimplePointsMap& ref, size_t nTrials,
    const mrpt::math::TPoint3Df& center, double halfRange)
{
  ASSERT_EQUAL_(map.livePointCount(), ref.size());

  for (size_t trial = 0; trial < nTrials; trial++)
  {
    const mrpt::math::TPoint3Df q = {
        static_cast<float>(center.x + rng.drawUniform(-halfRange, halfRange)),
        static_cast<float>(center.y + rng.drawUniform(-halfRange, halfRange)),
        static_cast<float>(center.z + rng.drawUniform(-halfRange, halfRange))};

    mrpt::math::TPoint3Df p;
    mrpt::math::TPoint3Df gt_p;
    float                 d     = 0;
    float                 gt_d  = 0;
    uint64_t              id    = 0;
    uint64_t              gt_id = 0;

    const bool ok    = map.nn_single_search(q, p, d, id);
    const bool gt_ok = ref.nn_single_search(q, gt_p, gt_d, gt_id);

    ASSERT_EQUAL_(ok, gt_ok);
    if (!ok) continue;

    ASSERT_NEAR_(d, gt_d, 1e-3f);
    ASSERT_NEAR_(p.x, gt_p.x, 1e-3f);
    ASSERT_NEAR_(p.y, gt_p.y, 1e-3f);
    ASSERT_NEAR_(p.z, gt_p.z, 1e-3f);
  }
}

// -------------------------------------------------------------------------
// A global SE(3) re-map must move every point and leave the index consistent
// with the new coordinates. Since CPointsMap::changeCoordinatesReference() is
// not virtual, this is checked both on the concrete type (intercepted right
// away) and through a base-class pointer (only detectable on the next query).
void test_change_coordinates_reference(bool viaBasePointer, mola::PointIndexType type, bool async)
{
  mola::IncrementalPointCloud map;
  useIndex(map, type, async);

  insertPoints(map, *randomCloud(3000, {0, 0, 0}, 20.0));

  // Leave tombstoned and recycled slots behind, so the rebuild has to preserve
  // the live set instead of blindly re-indexing the whole storage:
  map.keepOnlyPointsNear({5.0f, 0.0f, 0.0f}, 10.0);
  insertPoints(map, *randomCloud(1500, {5, 0, 0}, 8.0));

  const size_t liveBefore = map.livePointCount();
  ASSERT_(liveBefore > 100);

  const mrpt::poses::CPose3D T(1.0, -2.0, 0.5, 0.3, 0.15, -0.2);

  // Oracle: the very same live points, transformed with plain MRPT:
  const auto ref = bruteForceReference(map);
  ref->changeCoordinatesReference(T);

  if (viaBasePointer)
  {
    auto* asBase = static_cast<mrpt::maps::CPointsMap*>(&map);
    asBase->changeCoordinatesReference(T);
  }
  else
  {
    map.changeCoordinatesReference(T);
  }

  ASSERT_EQUAL_(map.livePointCount(), liveBefore);
  assertMatchesReference(map, *ref, 300, {6.0f, -2.0f, 0.5f}, 20.0);

  // The map must stay usable afterwards: insertion, slot recycling and trimming
  // all have to keep working on the rebuilt index.
  insertPoints(map, *randomCloud(1000, {6, -2, 0}, 6.0));
  map.keepOnlyPointsNear({6.0f, -2.0f, 0.0f}, 9.0);
  ASSERT_(map.livePointCount() > 0);

  assertMatchesReference(map, *bruteForceReference(map), 200, {6.0f, -2.0f, 0.0f}, 12.0);
}

// -------------------------------------------------------------------------
// The other two changeCoordinatesReference() overloads must leave the map in
// the same state as the CPose3D one they delegate to.
void test_change_coordinates_reference_overloads()
{
  const auto cloud = randomCloud(2000, {0, 0, 0}, 15.0);

  // a) The CPose2D overload:
  {
    mola::IncrementalPointCloud map;
    insertPoints(map, *cloud);
    map.keepOnlyPointsNear({3.0f, 0.0f, 0.0f}, 9.0);  // leave dead slots behind

    const mrpt::poses::CPose2D p2d(2.0, -1.0, 0.7);

    const auto ref = bruteForceReference(map);
    ref->changeCoordinatesReference(mrpt::poses::CPose3D(p2d));

    map.changeCoordinatesReference(p2d);
    assertMatchesReference(map, *ref, 200, {5.0f, -1.0f, 0.0f}, 15.0);
  }

  // b) The (other, pose) overload: our previous contents must be replaced by
  //    `other`'s, transformed.
  {
    mola::IncrementalPointCloud map;
    insertPoints(map, *randomCloud(500, {50, 50, 50}, 5.0));  // to be discarded

    const mrpt::poses::CPose3D T(-3.0, 4.0, 1.0, -0.4, 0.2, 0.1);

    const auto ref = mrpt::maps::CSimplePointsMap::Create();
    ref->changeCoordinatesReference(*cloud, T);

    map.changeCoordinatesReference(*cloud, T);
    assertMatchesReference(map, *ref, 200, {-3.0f, 4.0f, 1.0f}, 20.0);
  }
}

// -------------------------------------------------------------------------
// View-direction fields arrive in the sensor frame of each insertion. The map
// must keep them in its own frame, turn them with the coordinates, and use them
// to reject cov-to-cov pairs seen from opposite sides of a surface.

/// A 4x4 m planar patch as a point cloud observation, every point carrying the
/// same view vector (toward the sensor), in the cloud's frame: a wall on the
/// plane x=0, or ground on the plane z=0.
mrpt::obs::CObservationPointCloud surfaceObservation(
    const mrpt::math::TVector3D& view, bool ground = false)
{
  auto pc = mrpt::maps::CGenericPointsMap::Create();
  pc->registerField_float("view_x");
  pc->registerField_float("view_y");
  pc->registerField_float("view_z");
  for (int i = -20; i <= 20; i++)
  {
    for (int j = -20; j <= 20; j++)
    {
      const auto a = static_cast<float>(i * 0.1);
      const auto b = static_cast<float>(j * 0.1);
      if (ground)
      {
        pc->insertPointFast(a, b, 0.0f);
      }
      else
      {
        pc->insertPointFast(0.0f, a, b);
      }
      pc->insertPointField_float("view_x", static_cast<float>(view.x));
      pc->insertPointField_float("view_y", static_cast<float>(view.y));
      pc->insertPointField_float("view_z", static_cast<float>(view.z));
    }
  }
  pc->mark_as_modified();

  mrpt::obs::CObservationPointCloud obs;
  obs.pointcloud = pc;
  return obs;
}

mrpt::obs::CObservationPointCloud wallObservation(const mrpt::math::TVector3D& view)
{
  return surfaceObservation(view);
}

constexpr size_t WALL_POINTS = 41 * 41;

/// A cloud without a flat neighborhood (e.g. foliage), all its points seen
/// with `view`. Its plane-regularized covariances still look like planes.
mrpt::obs::CObservationPointCloud blobObservation(const mrpt::math::TVector3D& view)
{
  mrpt::random::CRandomGenerator blobRng(4321U);
  auto                           pc = mrpt::maps::CGenericPointsMap::Create();
  pc->registerField_float("view_x");
  pc->registerField_float("view_y");
  pc->registerField_float("view_z");
  for (size_t i = 0; i < WALL_POINTS; i++)
  {
    pc->insertPointFast(
        static_cast<float>(blobRng.drawUniform(-1.0, 1.0)),
        static_cast<float>(blobRng.drawUniform(-1.0, 1.0)),
        static_cast<float>(blobRng.drawUniform(-1.0, 1.0)));
    pc->insertPointField_float("view_x", static_cast<float>(view.x));
    pc->insertPointField_float("view_y", static_cast<float>(view.y));
    pc->insertPointField_float("view_z", static_cast<float>(view.z));
  }
  pc->mark_as_modified();
  mrpt::obs::CObservationPointCloud obs;
  obs.pointcloud = pc;
  return obs;
}

/// Number of cov-to-cov pairings between a blob mapped as seen with `mapView`
/// and the same blob observed with `queryView`.
size_t blobPairings(
    const mrpt::math::TVector3D& mapView, const mrpt::math::TVector3D& queryView,
    mola::ViewDirectionFilter mode)
{
  mola::IncrementalPointCloud global;
  global.creationOptions.view_direction_filter = mode;
  global.insertObservation(blobObservation(mapView), mrpt::poses::CPose3D::Identity());
  mola::IncrementalPointCloud local;
  local.insertObservation(blobObservation(queryView), mrpt::poses::CPose3D::Identity());

  mp2p_icp::MatchedPointWithCovList pairings;
  global.nn_search_cov2cov(local, mrpt::poses::CPose3D::Identity(), 0.5f, pairings);
  return pairings.size();
}

/// The view vector stored in storage slot `i`.
mrpt::math::TVector3D storedView(const mola::IncrementalPointCloud& map, size_t i)
{
  return {
      map.getPointField_float(i, "view_x"), map.getPointField_float(i, "view_y"),
      map.getPointField_float(i, "view_z")};
}

void assertSameVector(const mrpt::math::TVector3D& a, const mrpt::math::TVector3D& b)
{
  ASSERT_NEAR_(a.x, b.x, 1e-5);
  ASSERT_NEAR_(a.y, b.y, 1e-5);
  ASSERT_NEAR_(a.z, b.z, 1e-5);
}

void test_view_fields_in_map_frame()
{
  // Inserted with a robot pose, the stored views must be rotated like the points:
  const mrpt::poses::CPose3D  robotPose(1.0, 2.0, 0.3, mrpt::DEG2RAD(90.0), 0, 0);
  const mrpt::math::TVector3D viewInSensor(1.0, 0.0, 0.0);

  mola::IncrementalPointCloud map;
  map.insertObservation(wallObservation(viewInSensor), robotPose);
  ASSERT_(map.hasPointField("view_x"));
  ASSERT_EQUAL_(map.size(), WALL_POINTS);

  const auto expected = robotPose.rotateVector(viewInSensor);  // (0, 1, 0)
  for (size_t i = 0; i < map.size(); i++)
  {
    assertSameVector(storedView(map, i), expected);
  }

  // A global re-map turns them again:
  const mrpt::poses::CPose3D T(-2.0, 0.5, 0.0, 0.3, 0.2, -0.1);
  map.changeCoordinatesReference(T);
  const auto expectedAfter = T.rotateVector(expected);
  for (size_t i = 0; i < map.size(); i++)
  {
    assertSameVector(storedView(map, i), expectedAfter);
  }

  // And they survive a serialization round trip, still in the map frame:
  mrpt::io::CMemoryStream buf;
  auto                    arch = mrpt::serialization::archiveFrom(buf);
  arch << map;
  buf.Seek(0);
  mola::IncrementalPointCloud reloaded;
  arch >> reloaded;
  ASSERT_(reloaded.hasPointField("view_x"));
  ASSERT_EQUAL_(reloaded.size(), WALL_POINTS);
  assertSameVector(storedView(reloaded, 0), expectedAfter);
}

// Points appended into recycled storage slots are moved there by the map, and
// their view directions must still end up rotated into the map frame.
void test_view_fields_in_recycled_slots()
{
  const mrpt::math::TVector3D viewInSensor(1.0, 0.0, 0.0);

  mola::IncrementalPointCloud map;
  map.insertObservation(
      wallObservation(viewInSensor), mrpt::poses::CPose3D(0, 0, 0, mrpt::DEG2RAD(30.0), 0, 0));

  // Evict everything, so the next insertion reuses the freed slots:
  map.keepOnlyPointsNear({100.0f, 100.0f, 100.0f}, 1.0);
  ASSERT_EQUAL_(map.livePointCount(), 0U);
  ASSERT_(map.recyclableSlotCount() > 0);

  const mrpt::poses::CPose3D robotPose(-1.0, 0.5, 0.2, mrpt::DEG2RAD(-70.0), 0.1, 0.05);
  map.insertObservation(wallObservation(viewInSensor), robotPose);
  ASSERT_EQUAL_(map.livePointCount(), WALL_POINTS);

  const auto expected = robotPose.rotateVector(viewInSensor);
  const auto live     = map.liveCompactedCopy();
  for (size_t i = 0; i < live->size(); i++)
  {
    assertSameVector(
        {live->getPointField_float(i, "view_x"), live->getPointField_float(i, "view_y"),
         live->getPointField_float(i, "view_z")},
        expected);
  }
}

/// Points along the X axis, from x=firstId on, with their x in a field of each type
mrpt::obs::CObservationPointCloud observationWithAllFieldTypes(uint32_t firstId, uint32_t count)
{
  auto pts = mrpt::maps::CGenericPointsMap::Create();
  pts->registerField_float("f");
  pts->registerField_double("d");
  pts->registerField_uint16("u16");
  pts->registerField_uint8("u8");
  pts->registerField_uint32("u32");
  for (uint32_t id = firstId; id < firstId + count; id++)
  {
    pts->insertPointFast(static_cast<float>(id), 0, 0);
    pts->insertPointField_float("f", static_cast<float>(id));
    pts->insertPointField_double("d", static_cast<double>(id));
    pts->insertPointField_uint16("u16", static_cast<uint16_t>(id));
    pts->insertPointField_uint8("u8", static_cast<uint8_t>(id));
    pts->insertPointField_uint32("u32", id);
  }
  mrpt::obs::CObservationPointCloud obs;
  obs.pointcloud = pts;
  return obs;
}

// The fields of all types follow their points into the slots of others, and
// are gone after clearing the map.
void test_fields_of_all_types_in_recycled_slots()
{
  const auto check = [](const mola::IncrementalPointCloud& map, std::size_t expectedCount)
  {
    const auto live = map.liveCompactedCopy();
    ASSERT_EQUAL_(live->size(), expectedCount);
    for (std::size_t i = 0; i < live->size(); i++)
    {
      const auto id = static_cast<uint32_t>(live->getPointsBufferRef_x()[i]);
      ASSERT_EQUAL_(live->getPointField_float(i, "f"), static_cast<float>(id));
      ASSERT_EQUAL_(live->getPointField_double(i, "d"), static_cast<double>(id));
      ASSERT_EQUAL_(live->getPointField_uint16(i, "u16"), static_cast<uint16_t>(id));
      ASSERT_EQUAL_(live->getPointField_uint8(i, "u8"), static_cast<uint8_t>(id));
      ASSERT_EQUAL_(live->getPointField_uint32(i, "u32"), id);
    }
  };

  mola::IncrementalPointCloud map;
  map.insertObservation(observationWithAllFieldTypes(0, 100));
  check(map, 100);

  // Removes those from x=50 on, and then uses their slots again:
  map.keepOnlyPointsNear({0.0f, 0.0f, 0.0f}, 49.5);
  ASSERT_EQUAL_(map.recyclableSlotCount(), 50U);
  map.insertObservation(observationWithAllFieldTypes(200, 80));
  check(map, 130);

  map.clear();
  ASSERT_(!map.hasPointField("u32"));
  map.insertObservation(observationWithAllFieldTypes(300, 20));
  check(map, 20);
}

// An observation with coordinates only: the other fields of its points are zero,
// also for those in the slots of removed points.
void test_observation_without_fields_in_recycled_slots()
{
  mola::IncrementalPointCloud map;
  map.insertObservation(observationWithAllFieldTypes(1, 100));
  map.keepOnlyPointsNear({0.0f, 0.0f, 0.0f}, 50.5);
  ASSERT_EQUAL_(map.recyclableSlotCount(), 50U);

  constexpr size_t                    NUM_POINTS = 200;
  mrpt::obs::CObservationRotatingScan scan;
  scan.rowCount    = 1;
  scan.columnCount = NUM_POINTS;
  scan.rangeImage.resize(1, NUM_POINTS);
  scan.rangeImage.fill(1);
  scan.organizedPoints.resize(1, NUM_POINTS);
  for (size_t i = 0; i < NUM_POINTS; i++)
  {
    scan.organizedPoints(0, i) = {static_cast<float>(i), 3.0f, 1.0f};
  }
  map.insertObservation(scan);

  const auto live = map.liveCompactedCopy();
  ASSERT_EQUAL_(live->size(), 50U + NUM_POINTS);
  for (size_t i = 0; i < live->size(); i++)
  {
    const bool isOld = live->getPointsBufferRef_y()[i] == 0.0f;
    const auto id    = isOld ? static_cast<uint32_t>(live->getPointsBufferRef_x()[i]) : 0U;
    ASSERT_EQUAL_(live->getPointField_float(i, "f"), static_cast<float>(id));
    ASSERT_EQUAL_(live->getPointField_double(i, "d"), static_cast<double>(id));
    ASSERT_EQUAL_(live->getPointField_uint16(i, "u16"), static_cast<uint16_t>(id));
    ASSERT_EQUAL_(live->getPointField_uint8(i, "u8"), static_cast<uint8_t>(id));
    ASSERT_EQUAL_(live->getPointField_uint32(i, "u32"), id);
  }
}

struct ViewFilterSetup
{
  mola::ViewDirectionFilter mode        = mola::ViewDirectionFilter::MaxAngle;
  double                    maxAngleDeg = 120.0;
  bool                      enabled     = true;  // the master switch
};

/// Number of cov-to-cov pairings between `global` and its surface observed
/// with `queryViewInMap` (in the MAP frame). The query cloud is expressed in its
/// own frame, which `queryPose` maps onto the map.
size_t queryPairings(
    const mola::IncrementalPointCloud& global, const mrpt::math::TVector3D& queryViewInMap,
    bool ground)
{
  // Build the query cloud in its own frame by inserting the wall with the
  // inverse of the pose later given to the search. Insertion turns the view
  // vectors along with the points, so the search has to turn them back.
  const mrpt::poses::CPose3D queryPose(0.2, -0.1, 0.05, mrpt::DEG2RAD(160.0), 0.1, -0.05);
  const auto                 queryPoseInv = mrpt::poses::CPose3D::Identity() - queryPose;

  mola::IncrementalPointCloud local;
  local.insertObservation(surfaceObservation(queryViewInMap, ground), queryPoseInv);

  mp2p_icp::MatchedPointWithCovList pairings;
  global.nn_search_cov2cov(local, queryPose, 0.5f /*max search distance*/, pairings);
  return pairings.size();
}

/// Number of cov-to-cov pairings between a surface mapped as seen with
/// `mapView` and the same surface observed with `queryViewInMap` (both in the
/// MAP frame).
size_t surfacePairings(
    const mrpt::math::TVector3D& mapView, const mrpt::math::TVector3D& queryViewInMap, bool ground,
    const ViewFilterSetup& setup)
{
  mola::IncrementalPointCloud global;
  global.creationOptions.view_direction_filter     = setup.mode;
  global.creationOptions.max_view_angle_deg        = setup.maxAngleDeg;
  global.creationOptions.use_view_direction_filter = setup.enabled;
  global.insertObservation(surfaceObservation(mapView, ground), mrpt::poses::CPose3D::Identity());

  return queryPairings(global, queryViewInMap, ground);
}

/// A wall mapped as seen from +x, observed with `queryViewInMap`.
size_t wallPairings(const mrpt::math::TVector3D& queryViewInMap, const ViewFilterSetup& setup)
{
  return surfacePairings({1.0, 0.0, 0.0}, queryViewInMap, false /*wall*/, setup);
}

void test_view_direction_filter()
{
  const ViewFilterSetup angle;  // the keyframe map's test, 120 deg
  ViewFilterSetup       off;
  off.mode = mola::ViewDirectionFilter::None;
  ViewFilterSetup open180;
  open180.maxAngleDeg = 180.0;

  // Same side: every point pairs.
  ASSERT_EQUAL_(wallPairings({1.0, 0.0, 0.0}, angle), WALL_POINTS);

  // 60 deg apart, inside the default 120 deg: still paired.
  const double a60 = mrpt::DEG2RAD(60.0);
  ASSERT_EQUAL_(wallPairings({std::cos(a60), std::sin(a60), 0.0}, angle), WALL_POINTS);

  // Opposite side: every pair is rejected...
  ASSERT_EQUAL_(wallPairings({-1.0, 0.0, 0.0}, angle), 0U);

  // ...unless the filter is off, or its threshold opened to 180 deg:
  ASSERT_EQUAL_(wallPairings({-1.0, 0.0, 0.0}, off), WALL_POINTS);
  ASSERT_EQUAL_(wallPairings({-1.0, 0.0, 0.0}, open180), WALL_POINTS);
}

// The surface-side test must reject the two faces of a wall like the angle
// test does, but keep the same surface seen from very different directions on
// the same side, which the angle test rejects: ground observed from opposite
// azimuths, at a low elevation.
void test_view_filter_surface_side()
{
  ViewFilterSetup side;
  side.mode = mola::ViewDirectionFilter::SurfaceSide;
  const ViewFilterSetup angle;

  // The two faces of a wall: rejected by both tests.
  ASSERT_EQUAL_(wallPairings({-1.0, 0.0, 0.0}, side), 0U);

  // ...unless the master switch is off:
  ViewFilterSetup sideDisabled = side;
  sideDisabled.enabled         = false;
  ASSERT_EQUAL_(wallPairings({-1.0, 0.0, 0.0}, sideDisabled), WALL_POINTS);
  ASSERT_EQUAL_(wallPairings({1.0, 0.0, 0.0}, side), WALL_POINTS);

  // Ground seen at 20 deg of elevation from +x and from -x: 140 deg apart.
  const double                elev = mrpt::DEG2RAD(20.0);
  const mrpt::math::TVector3D fromPlusX(std::cos(elev), 0.0, std::sin(elev));
  const mrpt::math::TVector3D fromMinusX(-std::cos(elev), 0.0, std::sin(elev));

  ASSERT_EQUAL_(surfacePairings(fromPlusX, fromMinusX, true /*ground*/, angle), 0U);
  ASSERT_EQUAL_(surfacePairings(fromPlusX, fromMinusX, true /*ground*/, side), WALL_POINTS);

  // Views near grazing (under ~14.5 deg from the plane) are never judged, from
  // either side:
  for (const double deg : {3.0, 10.0})
  {
    const double                grazing = mrpt::DEG2RAD(deg);
    const mrpt::math::TVector3D below(-std::cos(grazing), 0.0, -std::sin(grazing));
    ASSERT_EQUAL_(surfacePairings(fromPlusX, below, true /*ground*/, side), WALL_POINTS);
  }

  // A cloud without a flat neighborhood (e.g. foliage) seen from opposite
  // sides: its regularized covariance still looks like a plane, but the side
  // test must not trust that normal.
  ASSERT_EQUAL_(blobPairings({1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0}, side.mode), WALL_POINTS);
  ASSERT_EQUAL_(blobPairings({1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0}, angle.mode), 0U);
}

// The gravity-aligned variant must tell apart the two faces of a horizontal
// surface down to grazing views, which SurfaceSide leaves unjudged (e.g. the top
// face of a floor slab, seen from just above it, against its underside mapped
// from below), and behave as SurfaceSide on everything else.
void test_view_filter_surface_side_gravity_aligned()
{
  ViewFilterSetup side;
  side.mode = mola::ViewDirectionFilter::SurfaceSide;
  ViewFilterSetup up;
  up.mode = mola::ViewDirectionFilter::SurfaceSideGravityAligned;

  const double                elev = mrpt::DEG2RAD(45.0);
  const mrpt::math::TVector3D fromBelow(std::cos(elev), 0.0, -std::sin(elev));
  const mrpt::math::TVector3D fromAbove(std::cos(elev), 0.0, std::sin(elev));

  for (const double deg : {3.0, 10.0})
  {
    const double                grazing = mrpt::DEG2RAD(deg);
    const mrpt::math::TVector3D grazingAbove(-std::cos(grazing), 0.0, std::sin(grazing));

    // Opposite faces, one view near grazing: only this mode rejects them.
    ASSERT_EQUAL_(surfacePairings(fromBelow, grazingAbove, true /*ground*/, side), WALL_POINTS);
    ASSERT_EQUAL_(surfacePairings(fromBelow, grazingAbove, true /*ground*/, up), 0U);

    // The same face, from opposite azimuths: kept.
    ASSERT_EQUAL_(surfacePairings(fromAbove, grazingAbove, true /*ground*/, up), WALL_POINTS);
  }

  // Views closer to the plane than its own cutoff (~1.7 deg) are not judged:
  const double                flat = mrpt::DEG2RAD(1.0);
  const mrpt::math::TVector3D flatAbove(-std::cos(flat), 0.0, std::sin(flat));
  ASSERT_EQUAL_(surfacePairings(fromBelow, flatAbove, true /*ground*/, up), WALL_POINTS);

  // Walls are judged as in SurfaceSide, by their normal...
  ASSERT_EQUAL_(wallPairings({-1.0, 0.0, 0.0}, up), 0U);
  ASSERT_EQUAL_(wallPairings({1.0, 0.0, 0.0}, up), WALL_POINTS);

  // ...so views near grazing on a wall are not judged, even with z components
  // of opposite signs:
  const double                tilt = mrpt::DEG2RAD(80.0);
  const mrpt::math::TVector3D wallFromAboveFront(std::cos(tilt), 0.0, std::sin(tilt));
  const mrpt::math::TVector3D wallFromBelowBack(-std::cos(tilt), 0.0, -std::sin(tilt));
  ASSERT_EQUAL_(
      surfacePairings(wallFromAboveFront, wallFromBelowBack, false /*wall*/, up), WALL_POINTS);

  // A cloud without a flat neighborhood is never trusted, whatever its normal:
  ASSERT_EQUAL_(blobPairings({0.0, 0.0, 1.0}, {0.0, 0.0, -1.0}, up.mode), WALL_POINTS);
  ASSERT_EQUAL_(blobPairings({1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0}, up.mode), WALL_POINTS);

  // On a 20 deg ramp, a view 3 deg below the horizontal can still see its top
  // face (17 deg above the ramp's plane), and one 3 deg above it its underside:
  // the sign of z is not the side there, and both modes must agree on them.
  const double                rampTilt = mrpt::DEG2RAD(20.0);
  const mrpt::poses::CPose3D  rampPose(0, 0, 0, 0, rampTilt, 0);
  const mrpt::math::TVector3D n   = rampPose.rotateVector({0.0, 0.0, 1.0});
  const double                dir = n.x > 0 ? 1.0 : -1.0;  // the downhill direction along x
  const double                low = mrpt::DEG2RAD(3.0);
  const mrpt::math::TVector3D downOntoTop(dir * std::cos(low), 0.0, -std::sin(low));
  const mrpt::math::TVector3D upOntoUnderside(-dir * std::cos(low), 0.0, std::sin(low));
  ASSERT_(downOntoTop.x * n.x + downOntoTop.z * n.z > 0.25);
  ASSERT_(upOntoUnderside.x * n.x + upOntoUnderside.z * n.z < -0.25);

  const auto lambdaRamp = [&](const mrpt::math::TVector3D& queryView, const ViewFilterSetup& setup)
  {
    // Insertion turns the view vectors with the points, so give them in the ramp's frame:
    mola::IncrementalPointCloud global;
    global.creationOptions.view_direction_filter = setup.mode;
    global.insertObservation(
        surfaceObservation(rampPose.inverseRotateVector({0.0, 0.0, 1.0}), true), rampPose);
    mola::IncrementalPointCloud local;
    local.insertObservation(
        surfaceObservation(rampPose.inverseRotateVector(queryView), true), rampPose);

    mp2p_icp::MatchedPointWithCovList pairings;
    global.nn_search_cov2cov(local, mrpt::poses::CPose3D::Identity(), 0.5f, pairings);
    return pairings.size();
  };
  // The same (top) face, with z components of opposite signs: kept.
  ASSERT_EQUAL_(lambdaRamp(downOntoTop, side), WALL_POINTS);
  ASSERT_EQUAL_(lambdaRamp(downOntoTop, up), WALL_POINTS);
  // Opposite faces, with z components of the same sign: rejected.
  ASSERT_EQUAL_(lambdaRamp(upOntoUnderside, side), 0U);
  ASSERT_EQUAL_(lambdaRamp(upOntoUnderside, up), 0U);
}

// The filter is on by default (SurfaceSide): a default map does not pair the two
// faces of a wall, and the option loads from its enum name, as a pipeline would.
void test_view_filter_default_and_config()
{
  {
    mola::IncrementalPointCloud global;
    ASSERT_(global.creationOptions.view_direction_filter == mola::ViewDirectionFilter::SurfaceSide);
  }
  ViewFilterSetup defaults;
  defaults.mode = mola::IncrementalPointCloud::TCreationOptions().view_direction_filter;
  ASSERT_EQUAL_(wallPairings({-1.0, 0.0, 0.0}, defaults), 0U);  // the two faces of a wall
  ASSERT_EQUAL_(wallPairings({1.0, 0.0, 0.0}, defaults), WALL_POINTS);

  mrpt::config::CConfigFileMemory cfg;
  cfg.write("opts", "view_direction_filter", "ViewDirectionFilter::SurfaceSide");
  cfg.write("opts", "use_view_direction_filter", false);
  cfg.write("opts", "max_view_angle_deg", 95.0);
  mola::IncrementalPointCloud::TCreationOptions opts;
  opts.loadFromConfigFile(cfg, "opts");
  ASSERT_(opts.view_direction_filter == mola::ViewDirectionFilter::SurfaceSide);
  ASSERT_(!opts.use_view_direction_filter);

  // An empty value, as a pipeline leaving the mode unset writes, keeps the default:
  mrpt::config::CConfigFileMemory cfgEmpty;
  cfgEmpty.write("opts", "view_direction_filter", "");
  mola::IncrementalPointCloud::TCreationOptions optsEmpty;
  optsEmpty.loadFromConfigFile(cfgEmpty, "opts");
  ASSERT_(optsEmpty.view_direction_filter == mola::ViewDirectionFilter::SurfaceSide);
  ASSERT_NEAR_(opts.max_view_angle_deg, 95.0, 1e-9);

  // The gravity-aligned variant loads by name, and survives serialization:
  mrpt::config::CConfigFileMemory cfgUp;
  cfgUp.write("opts", "view_direction_filter", "ViewDirectionFilter::SurfaceSideGravityAligned");
  mola::IncrementalPointCloud::TCreationOptions optsUp;
  optsUp.loadFromConfigFile(cfgUp, "opts");
  ASSERT_(optsUp.view_direction_filter == mola::ViewDirectionFilter::SurfaceSideGravityAligned);

  mrpt::io::CMemoryStream buf;
  auto                    arch = mrpt::serialization::archiveFrom(buf);
  optsUp.writeToStream(arch);
  buf.Seek(0);
  mola::IncrementalPointCloud::TCreationOptions optsLoaded;
  optsLoaded.readFromStream(arch);
  ASSERT_(optsLoaded.view_direction_filter == mola::ViewDirectionFilter::SurfaceSideGravityAligned);
}

// A re-map through the non-virtual base-class method moves the points without
// telling the map by how much, so their view directions cannot be turned: they
// must be dropped, and the filter must then stop rejecting pairs.
void test_view_fields_cleared_on_base_class_remap()
{
  const ViewFilterSetup       angle;
  mola::IncrementalPointCloud global;
  global.creationOptions.view_direction_filter = angle.mode;
  global.insertObservation(wallObservation({1.0, 0.0, 0.0}), mrpt::poses::CPose3D::Identity());
  ASSERT_EQUAL_(queryPairings(global, {-1.0, 0.0, 0.0}, false /*wall*/), 0U);

  // Out through the base class, back through the map's own method: the
  // geometry is restored, but the first move could not turn the directions.
  const mrpt::poses::CPose3D T(1.0, -2.0, 0.5, 0.3, 0.15, -0.2);
  static_cast<mrpt::maps::CPointsMap&>(global).changeCoordinatesReference(T);
  global.changeCoordinatesReference(mrpt::poses::CPose3D::Identity() - T);

  ASSERT_(global.hasPointField("view_x"));
  for (size_t i = 0; i < global.size(); i++)
  {
    assertSameVector(storedView(global, i), {0.0, 0.0, 0.0});
  }
  ASSERT_EQUAL_(queryPairings(global, {-1.0, 0.0, 0.0}, false /*wall*/), WALL_POINTS);
}

// A base-class re-map followed by an append before the next query: the rewrite
// must still be noticed, so that both the moved and the appended points are
// indexed at their current coordinates, and the view directions (now in an
// unknown frame) are dropped.
void test_base_class_remap_then_append()
{
  mola::IncrementalPointCloud map;
  map.insertObservation(wallObservation({1.0, 0.0, 0.0}), mrpt::poses::CPose3D::Identity());

  // Leave dead slots behind, so that the rebuild has to preserve them:
  map.keepOnlyPointsNear({0.0f, 0.0f, 0.0f}, 1.05);
  ASSERT_(map.livePointCount() < WALL_POINTS);

  const mrpt::poses::CPose3D T(1.0, -2.0, 0.5, 0.3, 0.15, -0.2);

  const auto ref = bruteForceReference(map);
  ref->changeCoordinatesReference(T);

  static_cast<mrpt::maps::CPointsMap&>(map).changeCoordinatesReference(T);

  // Appended through the inherited API, before any query:
  for (int i = 0; i < 50; i++)
  {
    const auto p = T.composePoint(mrpt::math::TPoint3D(
        rng.drawUniform(-1.0, 1.0), rng.drawUniform(-1.0, 1.0), rng.drawUniform(0.5, 1.5)));
    map.insertPoint(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z));
    ref->insertPoint(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z));
  }
  ref->mark_as_modified();

  assertMatchesReference(map, *ref, 300, T.translation().cast<float>(), 2.5);

  for (const char* f : {"view_x", "view_y", "view_z"})
  {
    const auto* v = map.getPointsBufferRef_float_field(f);
    ASSERT_(v != nullptr);
    for (const float x : *v)
    {
      ASSERT_EQUAL_(x, 0.0f);
    }
  }
}

// A frame change through MetricMapMergeCapable (the path generic code such as
// LO's map-frame re-leveling uses) must turn the view vectors and leave the
// index valid, unlike a base-class CPointsMap call.
void test_merge_capable_frame_change(mola::PointIndexType type, bool async)
{
  mola::IncrementalPointCloud map;
  useIndex(map, type, async);

  const mrpt::math::TVector3D view(1.0, 0.0, 0.0);
  map.insertObservation(wallObservation(view), mrpt::poses::CPose3D::Identity());
  ASSERT_EQUAL_(map.livePointCount(), WALL_POINTS);

  const mrpt::poses::CPose3D T(1.0, -2.0, 0.5, 0.3, 0.15, -0.2);
  static_cast<mp2p_icp::MetricMapMergeCapable&>(map).transform_map_left_multiply(T);

  ASSERT_EQUAL_(map.livePointCount(), WALL_POINTS);
  ASSERT_(map.hasPointField("view_x"));
  const auto expectedView = T.rotateVector(view);
  for (size_t i = 0; i < map.size(); i++)
  {
    assertSameVector(storedView(map, i), expectedView);
  }

  // The index is consistent with the moved points: the wall center is found
  // where T puts it.
  const auto            t = T.translation();
  mrpt::math::TPoint3Df center;
  center.x = static_cast<float>(t.x);
  center.y = static_cast<float>(t.y);
  center.z = static_cast<float>(t.z);
  mrpt::math::TPoint3Df nn;
  float                 d  = 0;
  uint64_t              id = 0;
  ASSERT_(map.nn_single_search(center, nn, d, id));
  ASSERT_NEAR_(d, 0.0f, 1e-3f);
}

// merge_with() appends the live points of another IncrementalPointCloud, with
// their fields, turned by the relative pose.
void test_merge_with_other_map()
{
  using mp2p_icp::MetricMapMergeCapable;

  const mrpt::poses::CPose3D  sourcePose(10.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  const mrpt::math::TVector3D sourceView(0.0, 1.0, 0.0);
  mola::IncrementalPointCloud target;
  target.insertObservation(wallObservation({1.0, 0.0, 0.0}), mrpt::poses::CPose3D::Identity());

  mola::IncrementalPointCloud source;
  source.insertObservation(wallObservation(sourceView), sourcePose);
  source.keepOnlyPointsNear({10.0f, 0.0f, 0.0f}, 1.05f);
  const size_t sourceLive = source.livePointCount();
  ASSERT_(sourceLive > 0 && sourceLive < WALL_POINTS);

  const mrpt::poses::CPose3D rel(1.0, 2.0, 0.0, 0.2, 0.0, 0.5);
  static_cast<MetricMapMergeCapable&>(target).merge_with(
      static_cast<MetricMapMergeCapable&>(source), rel);

  ASSERT_EQUAL_(target.livePointCount(), WALL_POINTS + sourceLive);

  // The merged points are found where the source pose and rel put them, with
  // the source view vector turned by both:
  const auto expectedView = rel.rotateVector(sourcePose.rotateVector(sourceView));
  const auto expectedPt =
      rel.composePoint(sourcePose.composePoint(mrpt::math::TPoint3D(0.0, 0.0, 0.0)));
  mrpt::math::TPoint3Df q;
  q.x = static_cast<float>(expectedPt.x);
  q.y = static_cast<float>(expectedPt.y);
  q.z = static_cast<float>(expectedPt.z);
  mrpt::math::TPoint3Df nn;
  float                 d  = 0;
  uint64_t              id = 0;
  ASSERT_(target.nn_single_search(q, nn, d, id));
  ASSERT_NEAR_(d, 0.0f, 1e-3f);
  assertSameVector(storedView(target, id), expectedView);

  // The original target points and their views are unchanged:
  mrpt::math::TPoint3Df origin;
  origin.x = 0.0f;
  origin.y = 0.0f;
  origin.z = 0.0f;
  ASSERT_(target.nn_single_search(origin, nn, d, id));
  ASSERT_NEAR_(d, 0.0f, 1e-3f);
  assertSameVector(storedView(target, id), {1.0, 0.0, 0.0});
}

// A corrupted filter mode in a stream must be rejected, not read as a mode that
// no filter branch recognizes.
void test_invalid_view_filter_mode_rejected()
{
  // Offsets from the end of the stream: the index type byte is followed by the
  // voxel size (v6) and the options of the pairs (v7), and the view filter mode
  // byte by the angle, the minimum distance between points (v5) and all those.
  constexpr size_t pairsFromEnd     = sizeof(double) + 1;
  constexpr size_t indexTypeFromEnd = pairsFromEnd + sizeof(float) + 1;
  constexpr size_t viewModeFromEnd  = indexTypeFromEnd + 2 * sizeof(double) + 1;

  for (const size_t fromEnd : {viewModeFromEnd, indexTypeFromEnd})
  {
    mrpt::io::CMemoryStream buf;
    auto                    arch = mrpt::serialization::archiveFrom(buf);
    mola::IncrementalPointCloud::TCreationOptions().writeToStream(arch);

    // Past the last value of both enums:
    constexpr uint8_t INVALID_MODE = 0xFF;
    static_cast<uint8_t*>(buf.getRawBufferData())[buf.getTotalBytesCount() - fromEnd] =
        INVALID_MODE;
    buf.Seek(0);

    bool rejected = false;
    try
    {
      mola::IncrementalPointCloud::TCreationOptions loaded;
      loaded.readFromStream(arch);
    }
    catch (const std::exception&)
    {
      rejected = true;
    }
    ASSERT_(rejected);
  }
}

/// Gives the tests access to the (protected) versioned serialization entry points.
struct SerializationProbe : public mola::IncrementalPointCloud
{
  using mola::IncrementalPointCloud::serializeFrom;
  using mola::IncrementalPointCloud::serializeTo;
};

// A map saved before view directions were kept in the map frame cannot tell
// which frame its stored ones are in, so loading it must drop them.
void test_legacy_view_fields_dropped_on_load()
{
  SerializationProbe map;
  map.insertObservation(wallObservation({1.0, 0.0, 0.0}), mrpt::poses::CPose3D::Identity());
  ASSERT_(map.hasPointField("view_x"));

  // A version-1 stream has the same layout, so the current writer can emulate it:
  mrpt::io::CMemoryStream buf;
  auto                    arch = mrpt::serialization::archiveFrom(buf);
  map.serializeTo(arch);
  buf.Seek(0);

  SerializationProbe reloaded;
  reloaded.serializeFrom(arch, 1 /*version*/);

  ASSERT_EQUAL_(reloaded.livePointCount(), map.livePointCount());
  ASSERT_(!reloaded.hasPointField("view_x"));
  ASSERT_(!reloaded.hasPointField("view_y"));
  ASSERT_(!reloaded.hasPointField("view_z"));
}

// -------------------------------------------------------------------------
// Radius searches from outside of the map: right with a radius that is just
// short of the closest point, or just enough, and without going through the
// whole map if there is nothing within reach.
void test_radius_search_far_from_map(mola::PointIndexType type)
{
  std::cout << "[radius search far from the map] " << indexName(type, false) << "\n";

  mola::IncrementalPointCloud map;
  useIndex(map, type);
  insertPoints(map, *randomCloud(100000, {0, 0, 0}, 100.0));

  const auto ref = bruteForceReference(map);
  for (int i = 0; i < 50; i++)
  {
    mrpt::math::TPoint3Df q = {
        static_cast<float>(rng.drawUniform(-150.0, 150.0)),
        static_cast<float>(rng.drawUniform(-150.0, 150.0)),
        static_cast<float>(rng.drawUniform(-150.0, 150.0))};
    q[i % 3] = (i % 2 == 0 ? 1.0f : -1.0f) * static_cast<float>(rng.drawUniform(100.0, 1000.0));

    mrpt::math::TPoint3Df closest;
    float                 sqrDist = 0;
    uint64_t              id      = 0;
    ASSERT_(ref->nn_single_search(q, closest, sqrDist, id));
    for (const float factor : {0.5f, 0.999f, 1.001f, 1.1f})
    {
      checkQueryAgainstReference(map, *ref, q, factor * sqrDist);
    }
  }

  // The smallest radius that takes the closest point, which may be the corner of
  // the box of the map. Its distance is rounded, and may be below the exact one:
  for (int i = 0; i < 2000; i++)
  {
    const auto coord = [](double maxAbs)
    { return static_cast<float>(rng.drawUniform(-maxAbs, maxAbs)); };

    mola::IncrementalPointCloud onePoint;
    useIndex(onePoint, type);
    onePoint.insertPoint(coord(50.0), coord(50.0), coord(50.0));

    const mrpt::math::TPoint3Df q(coord(1000.0), coord(1000.0), coord(1000.0));
    mrpt::math::TPoint3Df       closest;
    float                       sqrDist = 0;
    uint64_t                    id      = 0;
    ASSERT_(onePoint.nn_single_search(q, closest, sqrDist, id));

    std::vector<mrpt::math::TPoint3Df> pts;
    std::vector<float>                 dists;
    std::vector<uint64_t>              ids;
    const float smallestRadius = std::nextafter(sqrDist, std::numeric_limits<float>::max());
    onePoint.nn_radius_search(q, smallestRadius, pts, dists, ids, 0 /*maxPoints*/);
    ASSERT_EQUAL_(ids.size(), 1U);
  }

  const auto timeOfSearches = [&map](const mrpt::math::TPoint3Df& center)
  {
    std::vector<mrpt::math::TPoint3Df> pts;
    std::vector<float>                 dists;
    std::vector<uint64_t>              ids;
    const auto                         t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < 1000; i++)
    {
      const auto q = center + mrpt::math::TPoint3Df(0.01f * static_cast<float>(i), 0, 0);
      map.nn_radius_search(q, 1.0f, pts, dists, ids, 0 /*maxPoints*/);
    }
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  };
  const double timeInside = timeOfSearches({0, 0, 0});
  const double timeFar    = timeOfSearches({5000.0f, 0, 0});
  std::cout << "  1000 searches: " << 1e3 * timeInside << " ms inside of the map, " << 1e3 * timeFar
            << " ms far from it\n";
  // With a wide margin, for busy computers:
  ASSERT_LT_(timeFar, 0.02 + 10 * timeInside);
}

// -------------------------------------------------------------------------
// Cases a voxel grid could get wrong, checked on every index: points exactly
// on voxel boundaries and on both sides of the axis planes, queries far from
// the map (whose nearest neighbor lies many voxels away), isolated points, and
// radii covering the whole map.
void test_index_edge_cases(mola::PointIndexType type, bool async)
{
  std::cout << "[edge cases] " << indexName(type, async) << "\n";

  mola::IncrementalPointCloud map;
  useIndex(map, type, async);

  insertPoints(map, *randomCloud(500, {0, 0, 0}, 1.5));
  for (int i = -2; i <= 2; i++)
  {
    for (int j = -2; j <= 2; j++)
    {
      for (int k = -2; k <= 2; k++)
      {
        map.insertPoint(static_cast<float>(i), static_cast<float>(j), static_cast<float>(k));
      }
    }
  }
  map.insertPoint(50.0f, -30.0f, 2.0f);
  map.insertPoint(-200.0f, 10.0f, -5.0f);
  map.insertPoint(0.0f, 0.0f, -1000.0f);

  std::vector<mrpt::math::TPoint3Df> queries = {
      {0.0f, 0.0f, 0.0f},          {-0.0f, -0.0f, -0.0f}, {1e-7f, -1e-7f, 1e-7f},
      {-1.0f, -1.0f, -1.0f},       {0.5f, -0.5f, 0.0f},   {-2.5f, 2.5f, -2.5f},
      {50.0f, -30.0f, 2.5f},       {-150.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -500.0f},
      {5000.0f, 5000.0f, 5000.0f}, {-1e5f, 3.0f, -7.0f},  {0.0f, 2e6f, 0.0f}};
  for (int i = 0; i < 100; i++)
  {
    queries.emplace_back(
        static_cast<float>(rng.drawUniform(-300.0, 300.0)),
        static_cast<float>(rng.drawUniform(-300.0, 300.0)),
        static_cast<float>(rng.drawUniform(-300.0, 300.0)));
  }

  const auto ref = bruteForceReference(map);
  for (const auto& q : queries)
  {
    checkQueryAgainstReference(map, *ref, q, 4.0f);
    checkQueryAgainstReference(map, *ref, q, 1e8f /*all but the farthest*/, 50);
  }
}

// -------------------------------------------------------------------------
// The closest point is right outside of the voxel of the query, and another one
// inside of it is farther by just a few units in the last place. The query is
// closer to that face of the voxel than to the others.
void test_neighbor_right_outside_of_query_voxel(mola::PointIndexType type)
{
  constexpr float sqrDistOutside = 0.0625f;

  for (int axis = 0; axis < 3; axis++)
  {
    for (const bool upperSide : {false, true})
    {
      mrpt::math::TPoint3Df query(0.5f, 0.5f, 0.5f);
      query[axis] = upperSide ? 0.75f : 0.25f;

      auto outside  = query;
      outside[axis] = upperSide ? 1.0f : -1e-9f;
      auto inside   = query;
      inside[(axis + 1) % 3] += 0.1500003f;
      inside[(axis + 2) % 3] += 0.2000004f;

      mola::IncrementalPointCloud map;
      map.creationOptions.index_voxel_size = 1.0f;
      useIndex(map, type);
      map.insertPoint(inside);
      map.insertPoint(outside);

      mrpt::math::TPoint3Df p;
      float                 d  = 0;
      uint64_t              id = 0;
      ASSERT_(map.nn_single_search(query, p, d, id));
      ASSERT_EQUAL_(id, 1U);
      ASSERT_EQUAL_(d, sqrDistOutside);

      std::vector<mrpt::math::TPoint3Df> pts;
      std::vector<float>                 dists;
      std::vector<uint64_t>              ids;
      map.nn_radius_search(query, 0.0625001f, pts, dists, ids, 0 /*maxPoints*/);
      ASSERT_EQUAL_(ids.size(), 1U);
      ASSERT_EQUAL_(ids[0], 1U);
    }
  }
}

// -------------------------------------------------------------------------
// A point the voxel index cannot bucket (more than 2^30 voxels away from the
// origin) is left out of it, as a non-finite one is, without disturbing the
// others; a query that far is still answered.
void test_voxel_index_unindexable_points()
{
  mola::IncrementalPointCloud map;
  ASSERT_(map.creationOptions.index_type == mola::PointIndexType::VoxelHash);

  insertPoints(map, *randomCloud(300, {0, 0, 0}, 5.0));
  map.insertPoint(1e15f, 0.0f, 0.0f);
  ASSERT_EQUAL_(map.livePointCount(), 300UL);

  const auto ref = bruteForceReference(map);
  for (int i = 0; i < 50; i++)
  {
    const mrpt::math::TPoint3Df q = {
        static_cast<float>(rng.drawUniform(-10.0, 10.0)),
        static_cast<float>(rng.drawUniform(-10.0, 10.0)),
        static_cast<float>(rng.drawUniform(-10.0, 10.0))};
    checkQueryAgainstReference(map, *ref, q, 4.0f);
  }
  checkQueryAgainstReference(map, *ref, {1e15f, 0.0f, 0.0f}, 4.0f);
}

// -------------------------------------------------------------------------
// Points with any coordinate that is not finite are left out of the map, and
// all the indices keep the same points.
void test_non_finite_coordinates()
{
  constexpr float NaN = std::numeric_limits<float>::quiet_NaN();
  constexpr float INF = std::numeric_limits<float>::infinity();

  const std::vector<mrpt::math::TPoint3Df> invalidPoints = {
      {NaN, 1.0f, 2.0f}, {1.0f, NaN, 2.0f}, {1.0f, 2.0f, NaN}, {NaN, NaN, NaN},
      {INF, 1.0f, 2.0f}, {1.0f, INF, 2.0f}, {1.0f, 2.0f, -INF}};
  constexpr std::size_t NUM_VALID = 700;

  mrpt::obs::CObservationPointCloud obs;
  {
    const auto valid = randomCloud(NUM_VALID, {0, 0, 0}, 5.0);
    auto       pts   = mrpt::maps::CSimplePointsMap::Create();
    for (std::size_t i = 0; i < NUM_VALID; i++)
    {
      mrpt::math::TPoint3Df p;
      valid->getPointFast(i, p.x, p.y, p.z);
      pts->insertPoint(p.x, p.y, p.z);
      if (i % 10 == 5)
      {
        const auto& bad = invalidPoints[(i / 10) % invalidPoints.size()];
        pts->insertPoint(bad.x, bad.y, bad.z);
      }
    }
    obs.pointcloud = pts;
  }

  for (const auto& [type, async] : std::vector<std::pair<mola::PointIndexType, bool>>{
           {mola::PointIndexType::VoxelHash, false},
           {mola::PointIndexType::KDTree, false},
           {mola::PointIndexType::KDTree, true}})
  {
    std::cout << "[non-finite coordinates] " << indexName(type, async) << "\n";

    for (const double minDistance : {0.0, 0.01})
    {
      mola::IncrementalPointCloud map;
      map.creationOptions.min_distance_between_points = minDistance;
      useIndex(map, type, async);
      map.insertObservation(obs);
      ASSERT_EQUAL_(map.livePointCount(), NUM_VALID);
      ASSERT_EQUAL_(map.size(), NUM_VALID);

      // More neighbors than points, so any point that is indexed would show up:
      std::vector<mrpt::math::TPoint3Df> pts;
      std::vector<float>                 dists;
      std::vector<uint64_t>              ids;
      map.nn_multiple_search({0.1f, 0.2f, 0.3f}, NUM_VALID + 50, pts, dists, ids);
      ASSERT_EQUAL_(ids.size(), NUM_VALID);

      const auto refAll = bruteForceReference(map);
      for (int i = 0; i < 100; i++)
      {
        const mrpt::math::TPoint3Df q = {
            static_cast<float>(rng.drawUniform(-6.0, 6.0)),
            static_cast<float>(rng.drawUniform(-6.0, 6.0)),
            static_cast<float>(rng.drawUniform(-6.0, 6.0))};
        checkQueryAgainstReference(map, *refAll, q, 4.0f);
      }

      map.keepOnlyPointsNear({0.0f, 0.0f, 0.0f}, 3.0);
      const auto ref = bruteForceReference(map);
      ASSERT_EQUAL_(map.livePointCount(), ref->size());
      checkQueryAgainstReference(map, *ref, {0.1f, 0.2f, 0.3f}, 4.0f, 20);
    }

    // Also if the whole index is built again after inserting an observation:
    {
      mrpt::obs::CObservationRotatingScan scan;
      scan.rowCount    = 1;
      scan.columnCount = 4;
      scan.rangeImage.resize(1, 4);
      scan.rangeImage.fill(1);
      scan.organizedPoints.resize(1, 4);
      scan.organizedPoints(0, 0) = {1.0f, 2.0f, 3.0f};
      scan.organizedPoints(0, 1) = {1.0f, NaN, 3.0f};
      scan.organizedPoints(0, 2) = {4.0f, 5.0f, 6.0f};
      scan.organizedPoints(0, 3) = {1.0f, 2.0f, NaN};

      // All the points of the map are indexed again, also those of before:
      mola::IncrementalPointCloud map;
      map.insertionOptions.addToExistingPointsMap = false;
      useIndex(map, type, async);
      map.insertPoint(7.0f, 8.0f, 9.0f);
      map.insertPoint(7.0f, NaN, 9.0f);
      map.insertObservation(scan);
      ASSERT_EQUAL_(map.livePointCount(), 3U);
      ASSERT_EQUAL_(map.size(), 3U);
    }

    // Point by point they stay in the storage, but not in the index:
    mola::IncrementalPointCloud map;
    useIndex(map, type, async);
    insertPoints(map, *std::dynamic_pointer_cast<mrpt::maps::CSimplePointsMap>(obs.pointcloud));
    ASSERT_EQUAL_(map.livePointCount(), NUM_VALID);
  }
}

// -------------------------------------------------------------------------
// index_type and index_voxel_size: defaults, loading, switching the index of a
// populated map, and serialization.
void test_index_options()
{
  mola::IncrementalPointCloud map;
  ASSERT_(map.creationOptions.index_type == mola::PointIndexType::VoxelHash);
  ASSERT_EQUAL_(map.creationOptions.index_voxel_size, 1.0f);

  insertPoints(map, *randomCloud(1500, {0, 0, 0}, 10.0));
  const auto ref = bruteForceReference(map);

  const auto checkQueries = [&]()
  {
    ASSERT_EQUAL_(map.livePointCount(), 1500UL);
    for (int i = 0; i < 50; i++)
    {
      const mrpt::math::TPoint3Df q = {
          static_cast<float>(rng.drawUniform(-12.0, 12.0)),
          static_cast<float>(rng.drawUniform(-12.0, 12.0)),
          static_cast<float>(rng.drawUniform(-12.0, 12.0))};
      checkQueryAgainstReference(map, *ref, q, 4.0f);
    }
  };

  mrpt::config::CConfigFileMemory cfg;
  cfg.write("creationOptions", "index_type", "PointIndexType::KDTree");
  cfg.write("creationOptions", "index_voxel_size", "0.5");
  ASSERT_(map.trySetCreationOptions(cfg, "creationOptions"));
  ASSERT_(map.creationOptions.index_type == mola::PointIndexType::KDTree);
  ASSERT_EQUAL_(map.creationOptions.index_voxel_size, 0.5f);
  checkQueries();

  cfg.write("creationOptions", "index_type", "PointIndexType::VoxelHash");
  ASSERT_(map.trySetCreationOptions(cfg, "creationOptions"));
  ASSERT_(map.creationOptions.index_type == mola::PointIndexType::VoxelHash);
  checkQueries();

  mrpt::io::CMemoryStream buf;
  auto                    arch = mrpt::serialization::archiveFrom(buf);
  arch << map;
  buf.Seek(0);
  mola::IncrementalPointCloud loaded;
  arch >> loaded;
  ASSERT_(loaded.creationOptions.index_type == mola::PointIndexType::VoxelHash);
  ASSERT_EQUAL_(loaded.creationOptions.index_voxel_size, 0.5f);
  assertSameNNResults(map, loaded, 100, 12.0);
}

// -------------------------------------------------------------------------
// serialize_kdtree only applies to the k-d tree: a map using the voxel index
// is written without a baked index, and loads as usual.
void test_kdtree_bake_skipped_for_voxel_index()
{
  mola::IncrementalPointCloud map;
  insertPoints(map, *randomCloud(2000, {0, 0, 0}, 10.0));

  const auto bytesWritten = [&](bool bake)
  {
    map.creationOptions.serialize_kdtree = bake;
    mrpt::io::CMemoryStream buf;
    auto                    arch = mrpt::serialization::archiveFrom(buf);
    arch << map;
    return buf.getTotalBytesCount();
  };
  ASSERT_EQUAL_(bytesWritten(true), bytesWritten(false));

  map.creationOptions.serialize_kdtree = true;
  mrpt::io::CMemoryStream buf;
  auto                    arch = mrpt::serialization::archiveFrom(buf);
  arch << map;
  buf.Seek(0);
  mola::IncrementalPointCloud loaded;
  arch >> loaded;
  ASSERT_(loaded.creationOptions.index_type == mola::PointIndexType::VoxelHash);
  ASSERT_(loaded.creationOptions.serialize_kdtree);
  assertSameNNResults(map, loaded, 100, 10.0);
}

}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
  try
  {
    rng.randomize(1234U);

    test_queries_against_brute_force(mola::PointIndexType::VoxelHash, false);
    test_queries_against_brute_force(mola::PointIndexType::KDTree, false /*sync index*/);
    test_queries_against_brute_force(mola::PointIndexType::KDTree, true /*background rebuilds*/);
    test_partly_emptied_voxels(mola::PointIndexType::VoxelHash, false);
    test_partly_emptied_voxels(mola::PointIndexType::KDTree, false);
    test_moving_window_against_reference(mola::PointIndexType::VoxelHash);
    test_moving_window_against_reference(mola::PointIndexType::KDTree);
    test_reserve_points_same_map(mola::PointIndexType::VoxelHash);
    test_reserve_points_same_map(mola::PointIndexType::KDTree);
    test_radius_search_far_from_map(mola::PointIndexType::VoxelHash);
    test_radius_search_far_from_map(mola::PointIndexType::KDTree);
    test_index_edge_cases(mola::PointIndexType::VoxelHash, false);
    test_index_edge_cases(mola::PointIndexType::KDTree, false);
    test_neighbor_right_outside_of_query_voxel(mola::PointIndexType::VoxelHash);
    test_neighbor_right_outside_of_query_voxel(mola::PointIndexType::KDTree);
    test_voxel_index_unindexable_points();
    test_non_finite_coordinates();
    test_index_options();
    test_kdtree_bake_skipped_for_voxel_index();
    test_bounded_memory_under_churn();
    test_serialization_and_copy();
    test_cov2cov();
    test_pairing_order_is_canonical();
    test_min_distance_between_points();
    test_min_distance_against_reference(mola::PointIndexType::VoxelHash);
    test_min_distance_against_reference(mola::PointIndexType::KDTree);
    test_kdtree_bake_roundtrip_memory();
    test_load_kdtree_baked_with_nan();
    test_kdtree_bake_roundtrip_file();
    test_kdtree_bake_then_clear_and_reinsert();
    test_kdtree_bake_then_modify();
    test_kdtree_bake_disabled_by_default();
    test_change_coordinates_reference(
        false /*concrete type*/, mola::PointIndexType::VoxelHash, false);
    test_change_coordinates_reference(
        false /*concrete type*/, mola::PointIndexType::KDTree, false /*sync index*/);
    test_change_coordinates_reference(
        false /*concrete type*/, mola::PointIndexType::KDTree, true /*background rebuilds*/);
    // A base-class call cannot join a pending background rebuild before it
    // rewrites the coordinate buffers, so that combination is a data race by
    // construction and is deliberately not exercised here.
    test_change_coordinates_reference(
        true /*base-class pointer*/, mola::PointIndexType::VoxelHash, false);
    test_change_coordinates_reference(
        true /*base-class pointer*/, mola::PointIndexType::KDTree, false /*sync index*/);
    test_change_coordinates_reference_overloads();
    test_merge_capable_frame_change(mola::PointIndexType::VoxelHash, false);
    test_merge_capable_frame_change(mola::PointIndexType::KDTree, false);
    test_merge_capable_frame_change(mola::PointIndexType::KDTree, true);
    test_merge_with_other_map();
    test_view_fields_in_map_frame();
    test_view_fields_in_recycled_slots();
    test_fields_of_all_types_in_recycled_slots();
    test_observation_without_fields_in_recycled_slots();
    test_view_direction_filter();
    test_view_filter_surface_side();
    test_view_filter_surface_side_gravity_aligned();
    test_view_filter_default_and_config();
    test_legacy_view_fields_dropped_on_load();
    test_view_fields_cleared_on_base_class_remap();
    test_base_class_remap_then_append();
    test_invalid_view_filter_mode_rejected();

    std::cout << "All tests passed.\n";
  }
  catch (const std::exception& e)
  {
    std::cerr << e.what() << "\n";
    return 1;
  }
}
