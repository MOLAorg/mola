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
 * @file   test-mola_metric_maps_keyframemap.cpp
 * @brief  Unit tests for KeyframePointCloudMap: basic API, cov-to-cov NN
 *         matching, and the view-direction pairing filter.
 * @author Jose Luis Blanco Claraco
 * @date   Mar 2026
 */

#include <mola_metric_maps/KeyframePointCloudMap.h>
#include <mp2p_icp/NearestPointWithCovCapable.h>
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/viz/CPointCloudColoured.h>
#include <mrpt/viz/CSetOfObjects.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <numeric>
#include <set>
#include <thread>

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
namespace
{

/**
 * Build a CGenericPointsMap populated with the provided points.
 * Each entry is {x, y, z, view_x, view_y, view_z}; the view vector
 * must be a unit vector pointing FROM the point TOWARD the sensor.
 */
mrpt::maps::CGenericPointsMap::Ptr makeCloudWithViews(const std::vector<std::array<float, 6>>& pts)
{
  auto pc = mrpt::maps::CGenericPointsMap::Create();
  pc->registerField_float("view_x");
  pc->registerField_float("view_y");
  pc->registerField_float("view_z");

  for (const auto& p : pts)
  {
    pc->insertPointFast(p[0], p[1], p[2]);
    pc->insertPointField_float("view_x", p[3]);
    pc->insertPointField_float("view_y", p[4]);
    pc->insertPointField_float("view_z", p[5]);
  }
  pc->mark_as_modified();
  return pc;
}

/**
 * Return a flat grid of nx*ny points at height z0, all sharing the same
 * view direction (vx, vy, vz).  Points are spaced 1 m apart, centred near
 * the origin: x in [-(nx/2)..(nx/2-1)], y in [-(ny/2)..(ny/2-1)].
 *
 * Default nx=6, ny=5 → 30 points, enough for k_correspondences_for_cov=5.
 */
std::vector<std::array<float, 6>> makeGridPts(
    float z0 = 0.f, float vx = 0.f, float vy = 0.f, float vz = 1.f, size_t nx = 6, size_t ny = 5)
{
  std::vector<std::array<float, 6>> pts;
  pts.reserve(nx * ny);
  for (size_t i = 0; i < nx; ++i)
  {
    for (size_t j = 0; j < ny; ++j)
    {
      pts.push_back(
          {static_cast<float>(i) - static_cast<float>(nx) / 2,
           static_cast<float>(j) - static_cast<float>(ny) / 2, z0, vx, vy, vz});
    }
  }
  return pts;
}

/// Append a single point to an existing pts vector.
void appendPt(
    std::vector<std::array<float, 6>>& pts, float x, float y, float z, float vx, float vy, float vz)
{
  pts.push_back({x, y, z, vx, vy, vz});
}

/**
 * Build a single-keyframe KeyframePointCloudMap from the given pointcloud.
 *
 * @param pc        Source cloud (may carry view_{x,y,z} fields).
 * @param kf_pose   Pose of the keyframe in the map frame (default: identity).
 * @param k_cov     k_correspondences_for_cov (default: 5, small for tests).
 * @param max_kfs   max_search_keyframes (default: 1).
 */
mola::KeyframePointCloudMap makeMapFromCloud(
    const mrpt::maps::CPointsMap::Ptr& pc,
    const mrpt::poses::CPose3D& kf_pose = mrpt::poses::CPose3D::Identity(), uint32_t k_cov = 5,
    uint32_t max_kfs = 1)
{
  mola::KeyframePointCloudMap m;
  m.creationOptions.k_correspondences_for_cov = k_cov;
  m.creationOptions.max_search_keyframes      = max_kfs;

  auto obs        = mrpt::obs::CObservationPointCloud::Create();
  obs->pointcloud = pc;
  m.insertObservation(*obs, kf_pose);
  return m;
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

// Through a CMetricMap reference, the contents are reachable as points
// (e.g. for the ROS 2 bridge):
void test_as_points_map()
{
  const auto                        pts = makeGridPts();
  const mola::KeyframePointCloudMap m   = makeMapFromCloud(makeCloudWithViews(pts));

  const mrpt::maps::CMetricMap& asMetricMap = m;
  const auto*                   view        = mrpt::maps::asPointsMap(asMetricMap);
  ASSERT_(view != nullptr);
  ASSERT_EQUAL_(view->size(), pts.size());
}

// ── 1. Basic map lifecycle ──────────────────────────────────────────────────
void test_basic_ops()
{
  mola::KeyframePointCloudMap m;
  m.creationOptions.k_correspondences_for_cov = 5;

  ASSERT_(m.isEmpty());
  ASSERT_EQUAL_(m.point_count(), 0UL);

  // Insert a flat grid
  auto pts        = makeGridPts();  // 30 points
  auto obs        = mrpt::obs::CObservationPointCloud::Create();
  obs->pointcloud = makeCloudWithViews(pts);
  m.insertObservation(*obs);

  ASSERT_(!m.isEmpty());
  ASSERT_EQUAL_(m.point_count(), pts.size());

  const std::string s = m.asString();
  ASSERT_(!s.empty());
}

// ── 1b. Copies are complete, and safe while ICP prepares the map ──────────
void test_copy_while_preparing_icp()
{
  mola::KeyframePointCloudMap m;
  m.creationOptions.k_correspondences_for_cov = 5;
  m.creationOptions.max_search_keyframes      = 2;

  const int numKFs = 8;
  for (int kf = 0; kf < numKFs; ++kf)
  {
    auto obs        = mrpt::obs::CObservationPointCloud::Create();
    obs->pointcloud = makeCloudWithViews(makeGridPts());
    m.insertObservation(*obs, mrpt::poses::CPose3D::FromTranslation(kf * 10.0, 0, 0));
  }

  {
    const mola::KeyframePointCloudMap c = m;
    ASSERT_EQUAL_(c.point_count(), m.point_count());
    ASSERT_EQUAL_(c.nextFreeKeyFrameID_public(), m.nextFreeKeyFrameID_public());
    ASSERT_EQUAL_(c.creationOptions.max_search_keyframes, m.creationOptions.max_search_keyframes);
  }

  // One thread keeps rebuilding the ICP search submap at alternating poses,
  // as ICP does, while another one copies the map (as a GUI render would).
  // Run under TSan to check for data races.
  const int   numIters = 200;
  std::thread icpThread(
      [&]()
      {
        for (int i = 0; i < numIters; i++)
        {
          const double x = (i % 2 == 0) ? 0.0 : (numKFs - 1) * 10.0;
          m.icp_get_prepared_as_global(mrpt::poses::CPose3D::FromTranslation(x, 0, 0));
        }
      });

  // Joins the thread even if an assertion below throws:
  struct JoinGuard
  {
    std::thread& t;
    ~JoinGuard()
    {
      if (t.joinable())
      {
        t.join();
      }
    }
  } joinGuard{icpThread};

  for (int i = 0; i < numIters; i++)
  {
    const auto c = std::dynamic_pointer_cast<mola::KeyframePointCloudMap>(m.duplicateGetSmartPtr());
    ASSERT_(c);
    ASSERT_EQUAL_(c->point_count(), m.point_count());
    const auto bb = m.boundingBox();
    ASSERT_GT_(bb.max.x, bb.min.x);
  }
}

// ── 2. clear() empties the map ─────────────────────────────────────────────
void test_clear()
{
  auto m = makeMapFromCloud(makeCloudWithViews(makeGridPts()));
  ASSERT_(!m.isEmpty());
  m.clear();
  ASSERT_(m.isEmpty());
  ASSERT_EQUAL_(m.point_count(), 0UL);
}

// ── 3. Bounding box is sensible ────────────────────────────────────────────
void test_bounding_box()
{
  // Grid: x in [-3..2], y in [-2..2], z = 0
  auto m = makeMapFromCloud(makeCloudWithViews(makeGridPts(0.f)));

  const auto bb = m.boundingBox();
  ASSERT_GT_(bb.max.x, bb.min.x);
  ASSERT_GT_(bb.max.y, bb.min.y);
  // All points at z=0 → flat bounding box
  ASSERT_NEAR_(bb.min.z, 0.f, 1e-3f);
  ASSERT_NEAR_(bb.max.z, 0.f, 1e-3f);
}

// ── 4. point_count() sums across all keyframes ────────────────────────────
void test_point_count_multi_kf()
{
  using mrpt::literals::operator""_deg;

  const size_t                N = 30;
  mola::KeyframePointCloudMap m;
  m.creationOptions.k_correspondences_for_cov = 5;
  m.creationOptions.max_search_keyframes      = 3;

  for (int kf = 0; kf < 3; ++kf)
  {
    auto obs        = mrpt::obs::CObservationPointCloud::Create();
    obs->pointcloud = makeCloudWithViews(makeGridPts(static_cast<float>(kf) * 10.f));
    // Each KF is 10 m apart on z so they stay distinct
    m.insertObservation(
        *obs,
        mrpt::poses::CPose3D::FromXYZYawPitchRoll(0, 0, kf * 10.0, 0.0_deg, 0.0_deg, 0.0_deg));
  }

  ASSERT_EQUAL_(m.point_count(), 3 * N);
}

// ── 5. merge_with() joins two maps ────────────────────────────────────────
void test_merge_with()
{
  auto pts1 = makeGridPts(0.f);  // 30 pts at z=0
  auto pts2 = makeGridPts(50.f);  // 30 pts at z=50 m (no overlap)

  auto m1 = makeMapFromCloud(makeCloudWithViews(pts1));
  auto m2 = makeMapFromCloud(makeCloudWithViews(pts2));

  m1.merge_with(m2);

  ASSERT_EQUAL_(m1.point_count(), pts1.size() + pts2.size());
  ASSERT_(!m1.isEmpty());
}

// ── 6. TCreationOptions round-trip through serialization ──────────────────
void test_creation_options_roundtrip()
{
  mola::KeyframePointCloudMap m;
  m.creationOptions.use_view_direction_filter = false;
  // The last value of the enum, so the range check on load is exercised:
  m.creationOptions.view_direction_filter = mola::ViewDirectionFilter::SurfaceSideGravityAligned;
  m.creationOptions.max_view_angle_deg    = 75.0;
  m.creationOptions.k_correspondences_for_cov = 12;
  m.creationOptions.max_search_keyframes      = 4;
  m.creationOptions.rotation_distance_weight  = 3.5;
  m.creationOptions.num_diverse_keyframes     = 2;

  mrpt::io::CMemoryStream buf;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar << m;
  }
  buf.Seek(0);

  mola::KeyframePointCloudMap m2;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar >> m2;
  }

  ASSERT_EQUAL_(m2.creationOptions.use_view_direction_filter, false);
  ASSERT_(
      m2.creationOptions.view_direction_filter ==
      mola::ViewDirectionFilter::SurfaceSideGravityAligned);
  ASSERT_NEAR_(m2.creationOptions.max_view_angle_deg, 75.0, 1e-9);

  // A default map keeps the angle test, the only one before the mode existed:
  ASSERT_(
      mola::KeyframePointCloudMap::TCreationOptions().view_direction_filter ==
      mola::ViewDirectionFilter::MaxAngle);
  ASSERT_EQUAL_(m2.creationOptions.k_correspondences_for_cov, 12U);
  ASSERT_EQUAL_(m2.creationOptions.max_search_keyframes, 4U);
  ASSERT_NEAR_(m2.creationOptions.rotation_distance_weight, 3.5, 1e-9);
  ASSERT_EQUAL_(m2.creationOptions.num_diverse_keyframes, 2U);
}

// ── 7. Full map serialization preserves points and options ─────────────────
void test_serialization_roundtrip()
{
  auto pts = makeGridPts(0.f, 0.f, 0.f, 1.f);  // 30 pts, view=(0,0,1)
  auto m1  = makeMapFromCloud(makeCloudWithViews(pts));
  m1.creationOptions.use_view_direction_filter = true;
  m1.creationOptions.max_view_angle_deg        = 90.0;

  mrpt::io::CMemoryStream buf;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar << m1;
  }
  buf.Seek(0);

  mola::KeyframePointCloudMap m2;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar >> m2;
  }

  ASSERT_EQUAL_(m1.point_count(), m2.point_count());
  ASSERT_EQUAL_(m2.creationOptions.use_view_direction_filter, true);
  ASSERT_NEAR_(m2.creationOptions.max_view_angle_deg, 90.0, 1e-9);
}

// ── 8. NN pairings are formed (no view filter) ────────────────────────────
// Both clouds have identical xy positions but local is lifted by dz.
// All 30 local points should find their counterpart in the global cloud.
void test_nn_pairings_formed_no_view_filter()
{
  constexpr float kDz      = 0.05f;  // 5 cm lift
  constexpr float kMaxDist = 1.0f;

  auto global_pts = makeGridPts(0.f, 0.f, 0.f, 1.f);  // z=0
  auto local_pts  = makeGridPts(kDz, 0.f, 0.f, 1.f);  // z=0.05

  auto global_m = makeMapFromCloud(makeCloudWithViews(global_pts));
  auto local_m  = makeMapFromCloud(makeCloudWithViews(local_pts));

  // Disable filter so every within-radius pair passes
  global_m.creationOptions.use_view_direction_filter = false;

  global_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

  mp2p_icp::MatchedPointWithCovList pairings;
  global_m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), kMaxDist, pairings);

  ASSERT_EQUAL_(pairings.size(), global_pts.size());

  // Every pairing should have distance² ≈ dz²
  for (const auto& p : pairings)
  {
    const auto  diff = p.global - p.local;
    const float d2   = diff.sqrNorm();
    ASSERT_NEAR_(d2, kDz * kDz, 1e-4f);
  }
}

// ── 9. Pairing local/global indices are self-consistent ───────────────────
void test_pairing_indices_consistent()
{
  constexpr float kDz      = 0.02f;
  constexpr float kMaxDist = 1.0f;

  auto global_pts = makeGridPts(0.f, 0.f, 0.f, 1.f);
  auto local_pts  = makeGridPts(kDz, 0.f, 0.f, 1.f);

  auto global_m = makeMapFromCloud(makeCloudWithViews(global_pts));
  auto local_m  = makeMapFromCloud(makeCloudWithViews(local_pts));

  global_m.creationOptions.use_view_direction_filter = false;
  global_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

  mp2p_icp::MatchedPointWithCovList pairings;
  global_m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), kMaxDist, pairings);

  ASSERT_(!pairings.empty());

  for (const auto& p : pairings)
  {
    // cov_inv must be a valid (non-zero) matrix
    ASSERT_GT_(p.cov_inv.norm(), 0.f);

    // Coordinates stored in p.local/p.global must be finite
    for (int i = 0; i < 3; ++i)
    {
      ASSERT_(std::isfinite(p.local[i]));
      ASSERT_(std::isfinite(p.global[i]));
    }
  }
}

// ── 9b. Pairings come back in a canonical order, every run ────────────────
// The parallel path accumulates into thread-local vectors and merges them, and
// the merge order is unspecified. The resulting permutation reaches the
// solver's summation order and therefore the optimized pose, so it must not
// depend on which workers happened to run. Ascending local_idx is the order the
// sequential path produces, so asserting it also pins the parallel path to the
// sequential result.
void test_pairing_order_is_canonical()
{
  constexpr float kDz      = 0.02f;
  constexpr float kMaxDist = 1.0f;

  // Big enough that TBB really splits the range across workers: on a small
  // cloud the defect this guards against does not show up at all.
  constexpr size_t kNx = 200, kNy = 200;

  const auto global_pts = makeGridPts(0.f, 0.f, 0.f, 1.f, kNx, kNy);
  const auto local_pts  = makeGridPts(kDz, 0.f, 0.f, 1.f, kNx, kNy);

  for (const bool approximate : {false, true})
  {
    auto global_m = makeMapFromCloud(makeCloudWithViews(global_pts));
    global_m.creationOptions.use_view_direction_filter = false;
    global_m.creationOptions.approximate_cov           = approximate;
    global_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

    std::vector<std::pair<uint32_t, uint32_t>> reference;

    for (int rep = 0; rep < 5; ++rep)
    {
      auto local_m = makeMapFromCloud(makeCloudWithViews(local_pts));

      mp2p_icp::MatchedPointWithCovList pairings;
      global_m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), kMaxDist, pairings);

      ASSERT_(!pairings.empty());

      // Each local point yields at most one pairing, so the key is unique and
      // the order is strict:
      for (size_t i = 1; i < pairings.size(); ++i)
      {
        ASSERTMSG_(
            pairings[i - 1].local_idx < pairings[i].local_idx,
            "Pairings are not in canonical (ascending local_idx) order");
      }

      std::vector<std::pair<uint32_t, uint32_t>> idx;
      idx.reserve(pairings.size());
      for (const auto& p : pairings)
      {
        idx.emplace_back(p.local_idx, p.global_idx);
      }

      if (rep == 0)
      {
        reference = std::move(idx);
      }
      else
      {
        ASSERTMSG_(idx == reference, "The pairing list changed between identical runs");
      }
    }
  }
}

// ── 10. Points beyond max_search_distance are never paired ────────────────
void test_distance_threshold_respected()
{
  auto global_pts = makeGridPts(0.f, 0.f, 0.f, 1.f);
  // Local cloud displaced 5 m in z → well beyond any reasonable threshold
  auto local_pts = makeGridPts(5.f, 0.f, 0.f, 1.f);

  auto global_m = makeMapFromCloud(makeCloudWithViews(global_pts));
  auto local_m  = makeMapFromCloud(makeCloudWithViews(local_pts));

  global_m.creationOptions.use_view_direction_filter = false;
  global_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

  mp2p_icp::MatchedPointWithCovList pairings;
  global_m.nn_search_cov2cov(
      local_m, mrpt::poses::CPose3D::Identity(),
      /*max_search_distance=*/0.5f,  // smaller than the 5 m gap
      pairings);

  ASSERT_EQUAL_(pairings.size(), 0UL);
}

// ── 11. View filter: opposite views reject exactly one bad pair ────────────
//
// Scenario
// --------
// Global KF  (pose = identity, 30 background pts + P_bad + P_good)
//   • 30 background points at z=0,  view=(0,0,+1)   [front-face: seen from above]
//   • P_bad  at (kTrapX, 0, 0),     view=(0,0,−1)   [back-face: seen from below]
//   • P_good at (kGoodX, 0, 0),     view=(0,0,+1)   [front-face]
//
// Local KF  (same layout, z-offset by kDz, all view=(0,0,+1))
//   • 30 background counterparts at z=kDz
//   • Q_trap at (kTrapX, 0, kDz)  → NN in global = P_bad  (view angle 180°)
//   • Q_good at (kGoodX, 0, kDz)  → NN in global = P_good (view angle   0°)
//
// With filter ON (threshold 120°):
//   Q_trap → P_bad  rejected  (180° > 120°)     → 31 pairings total
// With filter OFF:
//   all 32 pairings pass
void test_view_filter_rejects_opposite_view_pairs()
{
  constexpr float kDz      = 0.02f;  // z offset between global and local
  constexpr float kMaxDist = 1.0f;  // generous search radius
  constexpr float kTrapX   = 10.0f;  // x of the "trap" (back-face) pair
  constexpr float kGoodX   = 20.0f;  // x of the "good" pair

  // ------ Global reference cloud ------
  auto global_pts = makeGridPts(0.f, 0.f, 0.f, 1.f);  // 30 bg, view=(0,0,+1)
  appendPt(global_pts, kTrapX, 0.f, 0.f, 0.f, 0.f, -1.f);  // P_bad:  back-face
  appendPt(global_pts, kGoodX, 0.f, 0.f, 0.f, 0.f, +1.f);  // P_good: front-face
  const size_t totalPts = global_pts.size();  // 32

  // ------ Local query cloud ------
  auto local_pts = makeGridPts(kDz, 0.f, 0.f, 1.f);  // 30 bg at z=kDz
  appendPt(local_pts, kTrapX, 0.f, kDz, 0.f, 0.f, +1.f);  // Q_trap: front-face
  appendPt(local_pts, kGoodX, 0.f, kDz, 0.f, 0.f, +1.f);  // Q_good: front-face
  ASSERT_EQUAL_(local_pts.size(), totalPts);

  auto global_m = makeMapFromCloud(makeCloudWithViews(global_pts));
  auto local_m  = makeMapFromCloud(makeCloudWithViews(local_pts));

  // Prepare reference submap once - it will carry view fields after the fix
  global_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

  // ---- filter ON (default 120°) ----
  global_m.creationOptions.use_view_direction_filter = true;
  global_m.creationOptions.max_view_angle_deg        = 120.0;
  {
    mp2p_icp::MatchedPointWithCovList pairings;
    global_m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), kMaxDist, pairings);
    // Q_trap→P_bad rejected (180° > 120°); all other 31 pairs pass
    ASSERT_EQUAL_(pairings.size(), totalPts - 1);
  }

  // ---- filter OFF ----
  global_m.creationOptions.use_view_direction_filter = false;
  {
    mp2p_icp::MatchedPointWithCovList pairings;
    global_m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), kMaxDist, pairings);
    // All 32 pairs pass
    ASSERT_EQUAL_(pairings.size(), totalPts);
  }
}

// ── View filter: SurfaceSide mode, in both cov2cov paths ──────────────────
// Ground seen at a low elevation from opposite azimuths is the same face of the
// surface: the angle test rejects it (140 deg apart), the surface-side test must
// not. The two faces of a surface must be rejected by both.
void test_view_filter_surface_side()
{
  constexpr float kDz      = 0.02f;
  constexpr float kMaxDist = 1.0f;

  const float cElev = std::cos(mrpt::DEG2RAD(20.0f));
  const float sElev = std::sin(mrpt::DEG2RAD(20.0f));

  for (const bool approximate : {false, true})
  {
    const auto lambdaPairings = [&](float vxQuery, float vzQuery, mola::ViewDirectionFilter mode)
    {
      // The grid is 1 m apart: a plane fit needs a wider neighborhood than the
      // default, or the covariance falls back to isotropic, which never
      // rejects. Set before inserting, since keyframes cache their covariances.
      mola::KeyframePointCloudMap global_m;
      global_m.creationOptions.k_correspondences_for_cov = 5;
      global_m.creationOptions.max_search_keyframes      = 1;
      global_m.creationOptions.max_distance_for_cov      = 3.0;
      global_m.creationOptions.view_direction_filter     = mode;
      global_m.creationOptions.approximate_cov           = approximate;
      {
        mrpt::obs::CObservationPointCloud obs;
        obs.pointcloud = makeCloudWithViews(makeGridPts(0.f, cElev, 0.f, sElev));
        global_m.insertObservation(obs, mrpt::poses::CPose3D::Identity());
      }
      auto local_m = makeMapFromCloud(makeCloudWithViews(makeGridPts(kDz, vxQuery, 0.f, vzQuery)));
      global_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

      mp2p_icp::MatchedPointWithCovList pairings;
      global_m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), kMaxDist, pairings);
      return pairings.size();
    };
    const size_t nPts = makeGridPts().size();

    // Same face, opposite azimuths:
    ASSERT_EQUAL_(lambdaPairings(-cElev, sElev, mola::ViewDirectionFilter::MaxAngle), 0U);
    ASSERT_EQUAL_(lambdaPairings(-cElev, sElev, mola::ViewDirectionFilter::SurfaceSide), nPts);
    ASSERT_EQUAL_(lambdaPairings(-cElev, sElev, mola::ViewDirectionFilter::None), nPts);

    // Opposite faces:
    ASSERT_EQUAL_(lambdaPairings(0.f, -1.f, mola::ViewDirectionFilter::SurfaceSide), 0U);

    // Opposite faces, the query view near grazing: only the gravity-aligned
    // variant judges them. It keeps the same face, like SurfaceSide:
    const float cGrazing = std::cos(mrpt::DEG2RAD(5.0f));
    const float sGrazing = std::sin(mrpt::DEG2RAD(5.0f));
    ASSERT_EQUAL_(
        lambdaPairings(-cGrazing, -sGrazing, mola::ViewDirectionFilter::SurfaceSide), nPts);
    ASSERT_EQUAL_(
        lambdaPairings(-cGrazing, -sGrazing, mola::ViewDirectionFilter::SurfaceSideGravityAligned),
        0U);
    ASSERT_EQUAL_(
        lambdaPairings(-cElev, sElev, mola::ViewDirectionFilter::SurfaceSideGravityAligned), nPts);
  }
}

// ── 12. View filter: similar views are never rejected ─────────────────────
// All view vectors are (0,0,+1) in both clouds.  Even with a very tight
// threshold of 10°, no pair should be rejected since angle = 0°.
void test_view_filter_accepts_aligned_views()
{
  constexpr float kDz      = 0.02f;
  constexpr float kMaxDist = 1.0f;

  auto global_pts = makeGridPts(0.f, 0.f, 0.f, 1.f);
  auto local_pts  = makeGridPts(kDz, 0.f, 0.f, 1.f);

  auto global_m = makeMapFromCloud(makeCloudWithViews(global_pts));
  auto local_m  = makeMapFromCloud(makeCloudWithViews(local_pts));

  global_m.creationOptions.use_view_direction_filter = true;
  global_m.creationOptions.max_view_angle_deg        = 10.0;  // very tight
  global_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

  mp2p_icp::MatchedPointWithCovList pairings;
  global_m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), kMaxDist, pairings);

  // 0° < 10° → all 30 pairs pass
  ASSERT_EQUAL_(pairings.size(), global_pts.size());
}

// ── 13. View filter: angle threshold controls exactly which pairs survive ──
//
// This test isolates the threshold arithmetic.  One pair has a view angle
// of 90° (dot = 0); the other pairs have angle = 0°.
//
//   threshold 60°  → cos = 0.5  → dot=0  <  0.5  → 90°-pair REJECTED
//   threshold 100° → cos ≈ −0.17 → dot=0 > −0.17 → 90°-pair ACCEPTED
void test_view_filter_angle_threshold_boundary()
{
  constexpr float kDz      = 0.02f;
  constexpr float kMaxDist = 1.0f;

  // Background: 30 pts all with matching view=(0,0,1) → always pass
  auto global_pts = makeGridPts(0.f, 0.f, 0.f, 1.f);
  auto local_pts  = makeGridPts(kDz, 0.f, 0.f, 1.f);

  // Add a "90-degree pair":
  //   Global P90 at (100, 0, 0)  with view = (1, 0, 0)  [+x direction]
  //   Local  Q90 at (100, 0, dz) with view = (0, 1, 0)  [+y direction]
  //   dot((1,0,0),(0,1,0)) = 0  → view angle = 90°
  appendPt(global_pts, 100.f, 0.f, 0.f, 1.f, 0.f, 0.f);  // P90
  appendPt(local_pts, 100.f, 0.f, kDz, 0.f, 1.f, 0.f);  // Q90

  const size_t totalPts = global_pts.size();  // 31

  auto global_m = makeMapFromCloud(makeCloudWithViews(global_pts));
  auto local_m  = makeMapFromCloud(makeCloudWithViews(local_pts));

  global_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

  // ---- threshold = 60°: cos(60°)=0.5 → dot=0 < 0.5 → 90°-pair REJECTED ----
  global_m.creationOptions.use_view_direction_filter = true;
  global_m.creationOptions.max_view_angle_deg        = 60.0;
  {
    mp2p_icp::MatchedPointWithCovList pairings;
    global_m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), kMaxDist, pairings);
    ASSERT_EQUAL_(pairings.size(), totalPts - 1);  // 90°-pair excluded
  }

  // ---- threshold = 100°: cos(100°)≈−0.174 → dot=0 > −0.174 → ACCEPTED ----
  global_m.creationOptions.max_view_angle_deg = 100.0;
  {
    mp2p_icp::MatchedPointWithCovList pairings;
    global_m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), kMaxDist, pairings);
    ASSERT_EQUAL_(pairings.size(), totalPts);  // 90°-pair now included
  }
}

// ── 14. View filter: graceful no-op when clouds have no view fields ─────────
// If neither cloud carries view_{x,y,z}, do_view_filter is false even when
// use_view_direction_filter=true.  Result must equal the no-filter case.
void test_view_filter_graceful_when_no_view_fields()
{
  constexpr float kDz      = 0.02f;
  constexpr float kMaxDist = 1.0f;

  // Use plain CSimplePointsMap (no custom fields)
  auto make_simple = [](float z) -> mrpt::maps::CPointsMap::Ptr
  {
    auto pts = makeGridPts(z);
    auto pc  = mrpt::maps::CSimplePointsMap::Create();
    for (const auto& p : pts)
    {
      pc->insertPoint(p[0], p[1], p[2]);
    }
    return pc;
  };

  auto global_m = makeMapFromCloud(make_simple(0.f));
  auto local_m  = makeMapFromCloud(make_simple(kDz));

  // Turn filter ON - but because there are no view fields, it cannot activate
  global_m.creationOptions.use_view_direction_filter = true;
  global_m.creationOptions.max_view_angle_deg        = 120.0;
  global_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

  mp2p_icp::MatchedPointWithCovList pairings;
  global_m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), kMaxDist, pairings);

  // All 30 pairs should pass because the filter had no data to work with
  ASSERT_EQUAL_(pairings.size(), 30UL);
}

// ── 15. View filter: local KF has non-trivial rotation ─────────────────────
//
// The local KF is inserted with a 90° CCW yaw rotation around z.
// View vectors stored in the local cloud are in the *local KF frame*; the
// filter must rotate them by R_local before comparing against the global
// reference vectors.
//
// Coordinate conventions (90° CCW yaw: R maps +x→+y, +y→−x, +z→+z):
//   R = [[0,−1,0],[+1,0,0],[0,0,1]]     R^T = [[0,+1,0],[−1,0,0],[0,0,1]]
//
// Setup
// -----
// Global (identity pose):
//   background grid for covariance + P at (50, 0, 0) with view=(0,+1,0)
//
// Local KF (90° CCW yaw, no translation):
//   background grid + Q whose LOCAL coords map to GLOBAL (50, 0, dz):
//     global (50, 0, dz) → local = R^T*(50,0,dz) = (0, −50, dz)
//
// Case A: local view q=(+1,0,0) → R*q=(0,+1,0) [matches P's global view]
//         dot=1, angle=0° → always ACCEPTED
//
// Case B: local view q=(0,−1,0) → R*q=(+1,0,0) [⊥ to P's global view (0,1,0)]
//         dot=0, angle=90°
//         threshold=60°  → rejected  (cos60°=0.5, 0 < 0.5)
//         threshold=100° → accepted  (cos100°≈−0.17, 0 > −0.17)

/// Search pairings for one where local coords ≈ lp and global coords ≈ gp.
bool hasPairing(
    const mp2p_icp::MatchedPointWithCovList& ps, const mrpt::math::TPoint3Df& lp,
    const mrpt::math::TPoint3Df& gp, float tol = 0.05f)
{
  for (const auto& p : ps)  // NOLINT
  {
    const auto dl  = p.local - lp;
    const auto dg  = p.global - gp;
    const bool lOk = dl.x * dl.x + dl.y * dl.y + dl.z * dl.z < tol * tol;
    const bool gOk = dg.x * dg.x + dg.y * dg.y + dg.z * dg.z < tol * tol;
    if (lOk && gOk)
    {
      return true;
    }
  }
  return false;
}

void test_view_filter_with_rotated_local_frame()
{
  constexpr float kDz      = 0.02f;
  constexpr float kMaxDist = 1.0f;

  // Global reference: background grid at z=0 + P with view=(0,+1,0)
  auto global_pts = makeGridPts(0.f, 0.f, 0.f, 1.f);  // bg: view=(0,0,+1)
  appendPt(global_pts, 50.f, 0.f, 0.f, 0.f, +1.f, 0.f);  // P: view=(0,+1,0)
  // const size_t kGlobalSize = global_pts.size();

  auto global_m = makeMapFromCloud(makeCloudWithViews(global_pts));
  global_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

  // 90° CCW yaw around z
  const auto localPose =
      mrpt::poses::CPose3D::FromXYZYawPitchRoll(0.0, 0.0, 0.0, mrpt::DEG2RAD(90.0), 0.0, 0.0);

  // Q in LOCAL frame: R^T * (50, 0, kDz) = (0, -50, kDz)
  const mrpt::math::TPoint3Df Q_local{0.f, -50.f, kDz};
  const mrpt::math::TPoint3Df P_global{50.f, 0.f, 0.f};

  // ---- Case A: local view (1,0,0) → R*(1,0,0)=(0,+1,0) ≡ P's global view ----
  {
    auto local_pts = makeGridPts(kDz, 0.f, 0.f, 1.f);  // bg
    appendPt(local_pts, Q_local.x, Q_local.y, Q_local.z, +1.f, 0.f, 0.f);

    auto local_m = makeMapFromCloud(makeCloudWithViews(local_pts), localPose);

    global_m.creationOptions.use_view_direction_filter = true;
    global_m.creationOptions.max_view_angle_deg        = 60.0;  // tight

    mp2p_icp::MatchedPointWithCovList pairings;
    global_m.nn_search_cov2cov(local_m, localPose, kMaxDist, pairings);

    // angle=0° < 60° → Q→P must be ACCEPTED
    ASSERT_(hasPairing(pairings, Q_local, P_global));
  }

  // ---- Case B: local view (0,−1,0) → R*(0,−1,0)=(+1,0,0) ⊥ P's view ----
  {
    auto local_pts = makeGridPts(kDz, 0.f, 0.f, 1.f);
    appendPt(local_pts, Q_local.x, Q_local.y, Q_local.z, 0.f, -1.f, 0.f);

    auto local_m = makeMapFromCloud(makeCloudWithViews(local_pts), localPose);

    // threshold=60° → cos(60°)=0.5, dot=0 < 0.5 → REJECTED
    global_m.creationOptions.max_view_angle_deg = 60.0;
    {
      mp2p_icp::MatchedPointWithCovList pairings;
      global_m.nn_search_cov2cov(local_m, localPose, kMaxDist, pairings);
      ASSERT_(!hasPairing(pairings, Q_local, P_global));
    }

    // threshold=100° → cos(100°)≈−0.174, dot=0 > −0.174 → ACCEPTED
    global_m.creationOptions.max_view_angle_deg = 100.0;
    {
      mp2p_icp::MatchedPointWithCovList pairings;
      global_m.nn_search_cov2cov(local_m, localPose, kMaxDist, pairings);
      ASSERT_(hasPairing(pairings, Q_local, P_global));
    }
  }
}

// ── 17. View filter pairing must be accepted regardless of KF heading ─────
//
// Regression test for the FilterMerge double-rotation bug: a keyframe's
// view_{x,y,z} fields must be expressed in the *local KF frame* regardless
// of the keyframe's absolute heading (see the contract documented at
// `TCreationOptions::use_view_direction_filter`). If view vectors were
// rotated twice (once by the inserter, once by `updatePointsGlobal()`), the
// effective residual rotation error would grow with the keyframe heading,
// eventually flipping an aligned-view pair into a "rejected" one. Sweeping
// heading in {0, 90, 180, 270} deg must accept the very same Q->P pair at
// every heading, since the underlying geometry (Q and P seen from the same
// direction) does not change with heading.
void test_view_filter_heading_sweep_pairing_accepted()
{
  constexpr float kDz      = 0.02f;
  constexpr float kMaxDist = 1.0f;

  // Global reference: background grid at z=0 + P with view=(0,+1,0).
  auto global_pts = makeGridPts(0.f, 0.f, 0.f, 1.f);  // bg: view=(0,0,+1)
  appendPt(global_pts, 50.f, 0.f, 0.f, 0.f, +1.f, 0.f);  // P: view=(0,+1,0)

  auto global_m = makeMapFromCloud(makeCloudWithViews(global_pts));
  global_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());
  global_m.creationOptions.use_view_direction_filter = true;
  global_m.creationOptions.max_view_angle_deg        = 60.0;  // tight

  for (const double heading_deg : {0.0, 90.0, 180.0, 270.0})
  {
    const auto kfPose = mrpt::poses::CPose3D::FromXYZYawPitchRoll(
        0.0, 0.0, 0.0, mrpt::DEG2RAD(heading_deg), 0.0, 0.0);

    // Q sits near P=(50,0,0) in the global frame, regardless of heading.
    // Express both its position and its view vector (which globally must
    // match P's view (0,+1,0)) in the LOCAL KF frame.
    const mrpt::math::TPoint3D  Q_global_pt{50.0, 0.0, kDz};
    const mrpt::math::TPoint3D  Q_local_pt = kfPose.inverseComposePoint(Q_global_pt);
    const mrpt::math::TVector3D localView  = kfPose.inverseRotateVector({0.0, 1.0, 0.0});

    auto local_pts = makeGridPts(kDz, 0.f, 0.f, 1.f);  // bg, local view=(0,0,+1)
    appendPt(
        local_pts, static_cast<float>(Q_local_pt.x), static_cast<float>(Q_local_pt.y),
        static_cast<float>(Q_local_pt.z), static_cast<float>(localView.x),
        static_cast<float>(localView.y), static_cast<float>(localView.z));

    auto local_m = makeMapFromCloud(makeCloudWithViews(local_pts), kfPose);

    mp2p_icp::MatchedPointWithCovList pairings;
    global_m.nn_search_cov2cov(local_m, kfPose, kMaxDist, pairings);

    const mrpt::math::TPoint3Df Q_local{
        static_cast<float>(Q_local_pt.x), static_cast<float>(Q_local_pt.y),
        static_cast<float>(Q_local_pt.z)};
    const mrpt::math::TPoint3Df P_global{50.f, 0.f, 0.f};
    ASSERT_(hasPairing(pairings, Q_local, P_global));
  }
}

// ── 18. View filter with a rotated *global* keyframe ──────────────────────
//
// Same geometry as the sweep above, but now it is the reference (global)
// map whose keyframe has a non-identity heading. Its view vectors are stored
// in the KF frame and turned into the map frame by `updatePointsGlobal()`;
// rotating them twice there (e.g. once by `insertAnotherMap()` and once more
// explicitly) leaves P's view off by the KF heading, rejecting the pair.
void test_view_filter_global_keyframe_heading_sweep()
{
  constexpr float kDz      = 0.02f;
  constexpr float kMaxDist = 1.0f;

  const mrpt::math::TPoint3D  P_global_pt{50.0, 0.0, 0.0};
  const mrpt::math::TVector3D P_global_view{0.0, 1.0, 0.0};

  // Local (query) map at the identity: Q near P, seen from the same side.
  auto local_pts = makeGridPts(kDz, 0.f, 0.f, 1.f);
  appendPt(local_pts, 50.f, 0.f, kDz, 0.f, +1.f, 0.f);
  auto local_m = makeMapFromCloud(makeCloudWithViews(local_pts));

  for (const double heading_deg : {0.0, 90.0, 180.0, 270.0})
  {
    const auto kfPose = mrpt::poses::CPose3D::FromXYZYawPitchRoll(
        0.0, 0.0, 0.0, mrpt::DEG2RAD(heading_deg), 0.0, 0.0);

    // P and its view, expressed in the global KF's local frame:
    const mrpt::math::TPoint3D  P_local_pt = kfPose.inverseComposePoint(P_global_pt);
    const mrpt::math::TVector3D localView  = kfPose.inverseRotateVector(P_global_view);

    auto global_pts = makeGridPts(0.f, 0.f, 0.f, 1.f);
    appendPt(
        global_pts, static_cast<float>(P_local_pt.x), static_cast<float>(P_local_pt.y),
        static_cast<float>(P_local_pt.z), static_cast<float>(localView.x),
        static_cast<float>(localView.y), static_cast<float>(localView.z));

    auto global_m = makeMapFromCloud(makeCloudWithViews(global_pts), kfPose);
    global_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());
    global_m.creationOptions.use_view_direction_filter = true;
    global_m.creationOptions.max_view_angle_deg        = 60.0;  // tight

    mp2p_icp::MatchedPointWithCovList pairings;
    global_m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), kMaxDist, pairings);

    const mrpt::math::TPoint3Df Q_local{50.f, 0.f, kDz};
    const mrpt::math::TPoint3Df P_global{50.f, 0.f, 0.f};
    ASSERTMSG_(
        hasPairing(pairings, Q_local, P_global),
        mrpt::format("Pair rejected with the global KF at heading %.0f deg", heading_deg));
  }
}

// ── 19. Per-KF pose plumbing ──────────────────────────────────────────────
//
// Covers:
//   - keyframePoses
//   - setKeyframePose (existing id, missing id is a no-op)
//   - lastInsertedKeyFrameID (none / after insert / after clear)
//   - drainEvictedKeyFrameIDs (returns then clears)
//   - nextFreeKeyFrameID_public
//   - eviction tracking via insertionOptions.remove_frames_farther_than
void test_kf_pose_plumbing()
{
  using mrpt::literals::operator""_deg;
  using mrpt::poses::CPose3D;
  using KFID = mola::KeyframePointCloudMap::KeyFrameID;

  mola::KeyframePointCloudMap m;
  m.creationOptions.k_correspondences_for_cov = 5;
  m.creationOptions.max_search_keyframes      = 3;

  // Fresh map: no last id, next id is 0.
  ASSERT_(!m.lastInsertedKeyFrameID().has_value());
  ASSERT_EQUAL_(m.nextFreeKeyFrameID_public(), KFID{0});
  ASSERT_(m.keyframePoses().empty());
  ASSERT_(m.drainEvictedKeyFrameIDs().empty());

  // Insert 3 KFs at distinct positions.
  std::vector<CPose3D> seedPoses = {
      CPose3D::FromXYZYawPitchRoll(0.0, 0.0, 0.0, 0.0_deg, 0.0_deg, 0.0_deg),
      CPose3D::FromXYZYawPitchRoll(2.0, 0.0, 0.0, 0.0_deg, 0.0_deg, 0.0_deg),
      CPose3D::FromXYZYawPitchRoll(4.0, 0.0, 0.0, 0.0_deg, 0.0_deg, 0.0_deg)};

  for (size_t i = 0; i < seedPoses.size(); ++i)
  {
    auto obs        = mrpt::obs::CObservationPointCloud::Create();
    obs->pointcloud = makeCloudWithViews(makeGridPts(static_cast<float>(i) * 10.f));
    const auto next = m.nextFreeKeyFrameID_public();
    ASSERT_EQUAL_(next, static_cast<KFID>(i));
    m.insertObservation(*obs, seedPoses[i]);
    const auto lastId = m.lastInsertedKeyFrameID();
    ASSERT_(lastId.has_value());
    ASSERT_EQUAL_(*lastId, static_cast<KFID>(i));
  }

  // keyframePoses returns a snapshot keyed by id.
  auto snap = m.keyframePoses();
  ASSERT_EQUAL_(snap.size(), seedPoses.size());
  for (size_t i = 0; i < seedPoses.size(); ++i)
  {
    ASSERT_NEAR_(snap.at(static_cast<KFID>(i)).x(), seedPoses[i].x(), 1e-9);
  }

  // Mutating the snapshot does not affect the map.
  snap.at(KFID{0}) = CPose3D::FromXYZYawPitchRoll(99.0, 0.0, 0.0, 0.0_deg, 0.0_deg, 0.0_deg);
  // Note the named local: keyframePoses() returns the snapshot by value, and
  // ASSERT_NEAR_() binds its argument to a `const auto&`. Reading through the
  // temporary would leave that reference dangling, since x() hands out a
  // reference into a map that dies with the enclosing declaration.
  const auto refetched = m.keyframePoses();
  ASSERT_NEAR_(refetched.at(KFID{0}).x(), 0.0, 1e-9);

  // setKeyframePose updates the stored pose.
  const auto newPose1 = CPose3D::FromXYZYawPitchRoll(2.0, 0.0, 1.5, 0.0_deg, 5.0_deg, 0.0_deg);
  m.setKeyframePose(KFID{1}, newPose1);
  const auto poseAfter = m.keyframePoses().at(KFID{1});
  ASSERT_NEAR_(poseAfter.x(), newPose1.x(), 1e-9);
  ASSERT_NEAR_(poseAfter.z(), newPose1.z(), 1e-9);
  const auto [y, p, r] = poseAfter.getYawPitchRoll();
  ASSERT_NEAR_(p, 5.0_deg, 1e-9);

  // setKeyframePose on a missing id is a no-op (does not throw, does not add).
  m.setKeyframePose(KFID{999}, CPose3D::Identity());
  ASSERT_EQUAL_(m.keyframePoses().size(), seedPoses.size());

  // No evictions yet.
  ASSERT_(m.drainEvictedKeyFrameIDs().empty());

  // Trigger partial eviction: insert a new KF at x=5, threshold=2.5 m.
  // KF 0 (dist 5) and KF 1 (dist ~3.35, since z was raised to 1.5) fall
  // outside the threshold; KF 2 at x=4 (dist 1) survives. Keeping at least
  // one KF in place preserves id monotonicity (next id = 3).
  m.insertionOptions.remove_frames_farther_than = 2.5;  // metres

  auto obs            = mrpt::obs::CObservationPointCloud::Create();
  obs->pointcloud     = makeCloudWithViews(makeGridPts(40.f));
  const auto poseNear = CPose3D::FromXYZYawPitchRoll(5.0, 0.0, 0.0, 0.0_deg, 0.0_deg, 0.0_deg);
  m.insertObservation(*obs, poseNear);

  const auto lastIdAfterEviction = m.lastInsertedKeyFrameID();
  ASSERT_(lastIdAfterEviction.has_value());
  ASSERT_EQUAL_(*lastIdAfterEviction, KFID{3});

  // drainEvictedKeyFrameIDs returns the ids of KFs dropped during the
  // last insertion(s), then clears its internal list.
  const auto evicted1 = m.drainEvictedKeyFrameIDs();
  ASSERT_EQUAL_(evicted1.size(), 2UL);
  std::set<KFID> evictedSet(evicted1.begin(), evicted1.end());
  ASSERT_(evictedSet.count(KFID{0}) == 1);
  ASSERT_(evictedSet.count(KFID{1}) == 1);

  // A second drain returns an empty vector.
  ASSERT_(m.drainEvictedKeyFrameIDs().empty());

  // After clear(), bookkeeping is reset.
  m.clear();
  ASSERT_(!m.lastInsertedKeyFrameID().has_value());
  ASSERT_(m.drainEvictedKeyFrameIDs().empty());
  ASSERT_EQUAL_(m.nextFreeKeyFrameID_public(), KFID{0});
}

// ── 21. Regroup: builds a multi-KF map along a line ───────────────────────
/// Inserts `nkf` keyframes of large overlapping grid clouds, spaced `spacing`
/// metres apart along +x. Returns the assembled map.
mola::KeyframePointCloudMap makeLinearMap(size_t nkf, double spacing, bool withViews = false)
{
  using mrpt::literals::      operator""_deg;
  mola::KeyframePointCloudMap m;
  m.creationOptions.k_correspondences_for_cov = 5;
  m.creationOptions.max_search_keyframes      = 3;

  for (size_t i = 0; i < nkf; ++i)
  {
    // Large grid (21x21, ~20 m span) so consecutive KFs overlap heavily.
    auto                        pts = makeGridPts(0.f, 0.f, 0.f, 1.f, 21, 21);
    mrpt::maps::CPointsMap::Ptr pc;
    if (withViews)
    {
      pc = makeCloudWithViews(pts);
    }
    else
    {
      auto simple = mrpt::maps::CSimplePointsMap::Create();
      for (const auto& p : pts)
      {
        simple->insertPoint(p[0], p[1], p[2]);
      }
      pc = simple;
    }
    auto obs        = mrpt::obs::CObservationPointCloud::Create();
    obs->pointcloud = pc;
    m.insertObservation(
        *obs, mrpt::poses::CPose3D::FromXYZYawPitchRoll(
                  static_cast<double>(i) * spacing, 0.0, 0.0, 0.0_deg, 0.0_deg, 0.0_deg));
  }
  return m;
}

// ── 21. Regroup reduces KF count and stays deterministic ──────────────────
void test_regroup_reduces_keyframes()
{
  auto m = makeLinearMap(/*nkf=*/15, /*spacing=*/3.0);
  ASSERT_EQUAL_(m.keyframePoses().size(), 15UL);

  mola::KeyframePointCloudMap::RegroupParams params;  // defaults
  auto                                       g1 = m.regroupKeyframes(params);
  ASSERT_(g1);
  ASSERT_(!g1->isEmpty());

  // Heavy overlap along the line must collapse 15 KFs into strictly fewer
  // super-keyframes.
  ASSERT_LT_(g1->keyframePoses().size(), 15UL);
  ASSERT_GT_(g1->keyframePoses().size(), 0UL);

  // Options are carried over from the source map.
  ASSERT_EQUAL_(g1->creationOptions.max_search_keyframes, m.creationOptions.max_search_keyframes);

  // Deterministic: same input + params -> same number of super-keyframes.
  auto g2 = m.regroupKeyframes(params);
  ASSERT_EQUAL_(g1->keyframePoses().size(), g2->keyframePoses().size());

  // Global bounding box is approximately preserved (points are not lost).
  const auto bbIn  = m.boundingBox();
  const auto bbOut = g1->boundingBox();
  ASSERT_NEAR_(bbIn.min.x, bbOut.min.x, 1.0f);
  ASSERT_NEAR_(bbIn.max.x, bbOut.max.x, 1.0f);
  ASSERT_NEAR_(bbIn.min.y, bbOut.min.y, 1.0f);
  ASSERT_NEAR_(bbIn.max.y, bbOut.max.y, 1.0f);
}

// ── 22. Regroup: every original pose is covered by ONE super-keyframe ──────
void test_regroup_single_kf_coverage()
{
  auto       m         = makeLinearMap(/*nkf=*/15, /*spacing=*/3.0);
  const auto origPoses = m.keyframePoses();

  mola::KeyframePointCloudMap::RegroupParams params;
  auto                                       g = m.regroupKeyframes(params);

  // Force single-active-KF localization behavior.
  g->creationOptions.max_search_keyframes = 1;

  for (const auto& [id, pose] : origPoses)
  {
    g->icp_get_prepared_as_global(pose);

    // With only ONE active super-keyframe selected, a point at the robot
    // location must still find a close neighbor: the group covers this pose.
    mrpt::math::TPoint3Df query{static_cast<float>(pose.x()), static_cast<float>(pose.y()), 0.f};
    mrpt::math::TPoint3Df result;
    float                 dsqr = 0;
    uint64_t              idx  = 0;
    const bool            ok   = g->nn_single_search(query, result, dsqr, idx);
    ASSERT_(ok);
    // The grids are 1 m spaced and centered on each KF, so the nearest point
    // to the robot location is well under 2 m if the pose is truly covered.
    ASSERT_LT_(dsqr, 4.0f);
  }
}

// ── 23. Regroup: empty input yields an empty (but valid) map ───────────────
void test_regroup_empty()
{
  mola::KeyframePointCloudMap                m;
  mola::KeyframePointCloudMap::RegroupParams params;
  auto                                       g = m.regroupKeyframes(params);
  ASSERT_(g);
  ASSERT_(g->isEmpty());
}

// ── 24. Regroup: output survives serialization round-trip ──────────────────
void test_regroup_serialization_roundtrip()
{
  auto m = makeLinearMap(/*nkf=*/12, /*spacing=*/3.0, /*withViews=*/true);

  mola::KeyframePointCloudMap::RegroupParams params;
  auto                                       g = m.regroupKeyframes(params);
  ASSERT_(!g->isEmpty());

  const auto nKF  = g->keyframePoses().size();
  const auto nPts = g->point_count();

  mrpt::io::CMemoryStream buf;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar << *g;
  }
  buf.Seek(0);

  mola::KeyframePointCloudMap g2;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar >> g2;
  }

  ASSERT_EQUAL_(g2.keyframePoses().size(), nKF);
  ASSERT_EQUAL_(g2.point_count(), nPts);
}

// ── 26. Regroup: voxel decimation shrinks the cloud and keeps view fields ──
// Two identical, fully-overlapping keyframes are merged into one super-keyframe
// with merge_decimate_voxel>0. The duplicated points must collapse (fewer points
// than the 2x input), and the per-point view-direction fields must survive the
// decimation - verified functionally: with the view filter ON, an opposite-view
// pair is rejected ONLY if the regrouped+decimated global cloud still carries
// view fields, so ON must yield fewer pairings than OFF.
void test_regroup_decimation_preserves_views()
{
  using mrpt::poses::CPose3D;
  constexpr float kDz      = 0.02f;
  constexpr float kMaxDist = 1.0f;
  constexpr float kBackX   = 20.0f;  // outside the grid, so it is an isolated NN

  const auto makeKfPts = []
  {
    auto pts = makeGridPts(0.f, 0.f, 0.f, 1.f, 10, 10);  // 100 pts, view=(0,0,+1)
    appendPt(pts, kBackX, 0.f, 0.f, 0.f, 0.f, -1.f);  // back-face pt, view=(0,0,-1)
    return pts;
  };

  mola::KeyframePointCloudMap m;
  m.creationOptions.k_correspondences_for_cov = 5;
  m.creationOptions.max_search_keyframes      = 1;
  for (int k = 0; k < 2; ++k)
  {
    auto obs        = mrpt::obs::CObservationPointCloud::Create();
    obs->pointcloud = makeCloudWithViews(makeKfPts());
    m.insertObservation(*obs, CPose3D::Identity());  // identical -> full overlap
  }
  const auto inPts = m.point_count();  // 2 * 101 = 202

  mola::KeyframePointCloudMap::RegroupParams params;
  params.merge_decimate_voxel = 0.5;  // dedup the co-located duplicate points
  auto g                      = m.regroupKeyframes(params);
  ASSERT_(!g->isEmpty());

  // Decimation must collapse the two identical clouds.
  ASSERT_LT_(g->point_count(), inPts);
  ASSERT_LT_(g->point_count(), inPts * 3 / 4);

  // Local query cloud: grid (for covariances) + a FRONT-face point whose nearest
  // neighbor in the global cloud is the back-face point.
  auto localPts = makeGridPts(kDz, 0.f, 0.f, 1.f, 10, 10);
  appendPt(localPts, kBackX, 0.f, kDz, 0.f, 0.f, 1.f);  // front-face, view=(0,0,+1)
  auto local_m = makeMapFromCloud(makeCloudWithViews(localPts));

  g->creationOptions.max_search_keyframes = 1;
  g->icp_get_prepared_as_global(CPose3D::Identity());

  g->creationOptions.use_view_direction_filter = true;
  g->creationOptions.max_view_angle_deg        = 120.0;
  mp2p_icp::MatchedPointWithCovList pairingsOn;
  g->nn_search_cov2cov(local_m, CPose3D::Identity(), kMaxDist, pairingsOn);

  g->creationOptions.use_view_direction_filter = false;
  mp2p_icp::MatchedPointWithCovList pairingsOff;
  g->nn_search_cov2cov(local_m, CPose3D::Identity(), kMaxDist, pairingsOff);

  // View fields survived decimation -> the opposite-view pair was rejected.
  ASSERT_LT_(pairingsOn.size(), pairingsOff.size());
}

// ── 25. serialize_kdtrees round-trips the stream correctly ─────────────────
// Whether or not the MRPT build provides the KD-tree save/load API, the map
// serialization must stay stream-aligned with serialize_kdtrees enabled, and
// the loaded map must remain fully functional (points + NN queries).
void test_kdtree_serialization_roundtrip()
{
  auto m = makeMapFromCloud(makeCloudWithViews(makeGridPts(0.f, 0.f, 0.f, 1.f, 10, 10)));
  m.creationOptions.serialize_kdtrees = true;

  mrpt::io::CMemoryStream buf;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar << m;
  }
  buf.Seek(0);

  mola::KeyframePointCloudMap m2;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar >> m2;
  }

  ASSERT_EQUAL_(m2.point_count(), m.point_count());
  ASSERT_(m2.creationOptions.serialize_kdtrees == true);

  // Functional: prepare a single-KF submap and run a NN query on the loaded map.
  m2.creationOptions.max_search_keyframes = 1;
  m2.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());
  mrpt::math::TPoint3Df query{0.f, 0.f, 0.f};
  mrpt::math::TPoint3Df result;
  float                 dsqr = 0;
  uint64_t              idx  = 0;
  ASSERT_(m2.nn_single_search(query, result, dsqr, idx));
  ASSERT_LT_(dsqr, 4.0f);
}

// ── 34. serialize_covariances round-trips and yields identical covariances ──
// A map baked with serialize_covariances must, after load, produce the exact same
// cov-to-cov pairings (including cov_inv) as one that computed its covariances at
// runtime. This proves both that the persisted covariances are installed and used
// (not silently recomputed), and that the approximate_cov path querying each KF's
// own local (baked) KD-tree yields the same result as before.
void test_covariance_serialization_roundtrip()
{
  constexpr float kDz      = 0.02f;
  constexpr float kMaxDist = 1.0f;

  auto global_pts = makeGridPts(0.f, 0.f, 0.f, 1.f, 10, 10);
  auto local_pts  = makeGridPts(kDz, 0.f, 0.f, 1.f, 10, 10);

  // Reference map: covariances computed at runtime.
  auto ref_m                            = makeMapFromCloud(makeCloudWithViews(global_pts));
  ref_m.creationOptions.approximate_cov = true;
  ref_m.creationOptions.use_view_direction_filter = false;

  // Baked map: same points, covariances serialized into the stream.
  auto bake_m                            = makeMapFromCloud(makeCloudWithViews(global_pts));
  bake_m.creationOptions.approximate_cov = true;
  bake_m.creationOptions.use_view_direction_filter = false;
  bake_m.creationOptions.serialize_covariances     = true;

  mrpt::io::CMemoryStream buf;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar << bake_m;
  }
  buf.Seek(0);
  mola::KeyframePointCloudMap loaded_m;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar >> loaded_m;
  }

  ASSERT_(loaded_m.creationOptions.serialize_covariances == true);
  ASSERT_EQUAL_(loaded_m.point_count(), global_pts.size());

  const auto run = [&](mola::KeyframePointCloudMap& m)
  {
    auto local_m = makeMapFromCloud(makeCloudWithViews(local_pts));
    m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());
    mp2p_icp::MatchedPointWithCovList ps;
    m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), kMaxDist, ps);
    // Sort indices, not the pairings themselves, to avoid heapsort/std::sort
    // passing the (over-aligned) point_with_cov_pair_t by value.
    std::vector<size_t> order(ps.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(
        order.begin(), order.end(),
        [&ps](size_t i, size_t j) { return ps[i].local_idx < ps[j].local_idx; });
    mp2p_icp::MatchedPointWithCovList sorted;
    sorted.reserve(ps.size());
    for (size_t idx : order)
    {
      sorted.push_back(ps[idx]);
    }
    return sorted;
  };

  auto refPs    = run(ref_m);
  auto loadedPs = run(loaded_m);

  ASSERT_EQUAL_(refPs.size(), loadedPs.size());
  ASSERT_GT_(refPs.size(), 0UL);
  for (size_t i = 0; i < refPs.size(); i++)
  {
    ASSERT_EQUAL_(refPs[i].local_idx, loadedPs[i].local_idx);
    ASSERT_NEAR_((refPs[i].global - loadedPs[i].global).norm(), 0.f, 1e-5f);
    ASSERT_NEAR_((refPs[i].cov_inv - loadedPs[i].cov_inv).norm(), 0.0f, 1e-4f);
  }
}

// ── 22. Debug per-keyframe coloring env var ───────────────────────────────
/// With MOLA_KEYFRAME_MAP_VIZ_COLOR_BY_KF=1 every keyframe must be rendered
/// with a single, uniform color, and different keyframes must get different
/// colors (so regrouped clusters are visually distinguishable).
void test_viz_color_by_kf()
{
  constexpr size_t nkf = 3;
  auto             m   = makeLinearMap(nkf, 5.0);

  // Note: getVisualizationInto() caches the env var value in a thread_local,
  // so this test must be the only one that reads it (it is).
  setenv("MOLA_KEYFRAME_MAP_VIZ_COLOR_BY_KF", "1", 1);
  auto glObj = m.getVisualization();
  unsetenv("MOLA_KEYFRAME_MAP_VIZ_COLOR_BY_KF");

  ASSERT_(glObj);

  // Collect the (uniform) color of each point-cloud child object.
  std::set<uint32_t> distinctColors;
  size_t             cloudObjs = 0;
  for (const auto& child : *glObj)
  {
    auto pc = std::dynamic_pointer_cast<mrpt::viz::CPointCloudColoured>(child);
    if (!pc || pc->size() == 0)
    {
      continue;
    }
    ++cloudObjs;

    const auto c0 = pc->getPointColor(0);
    for (size_t i = 1; i < pc->size(); ++i)
    {
      const auto ci = pc->getPointColor(i);
      ASSERT_EQUAL_(ci.R, c0.R);
      ASSERT_EQUAL_(ci.G, c0.G);
      ASSERT_EQUAL_(ci.B, c0.B);
    }
    distinctColors.insert(
        (static_cast<uint32_t>(c0.R) << 16) | (static_cast<uint32_t>(c0.G) << 8) |
        static_cast<uint32_t>(c0.B));
  }

  ASSERT_EQUAL_(cloudObjs, nkf);
  ASSERT_EQUAL_(distinctColors.size(), nkf);
}

// ── 20. Default filter parameters are sane ────────────────────────────────
void test_default_creation_options()
{
  mola::KeyframePointCloudMap m;
  ASSERT_(m.creationOptions.use_view_direction_filter == true);
  ASSERT_NEAR_(m.creationOptions.max_view_angle_deg, 120.0, 1e-9);
  ASSERT_GT_(m.creationOptions.k_correspondences_for_cov, 0U);
  ASSERT_GT_(m.creationOptions.max_search_keyframes, 0U);
  ASSERT_(m.creationOptions.approximate_cov == false);
  ASSERT_(m.creationOptions.serialize_kdtrees == false);
  ASSERT_(m.creationOptions.serialize_covariances == false);
}

// ---------------------------------------------------------------------------
// approximate_cov: per-active-KF KD-tree queries instead of a merged submap
// (see TCreationOptions::approximate_cov / nn_search_cov2cov_approximate()).
// ---------------------------------------------------------------------------

// ── 27. approximate_cov round-trips through serialization ─────────────────
void test_approximate_cov_option_roundtrip()
{
  mola::KeyframePointCloudMap m;
  m.creationOptions.approximate_cov = true;

  mrpt::io::CMemoryStream buf;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar << m;
  }
  buf.Seek(0);

  mola::KeyframePointCloudMap m2;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar >> m2;
  }
  ASSERT_(m2.creationOptions.approximate_cov == true);
}

// ── 28. approximate_cov requires icp_get_prepared_as_global() first ───────
// Mirrors the exact-mode contract: calling nn_search_cov2cov() without a prior
// icp_get_prepared_as_global() must fail loudly rather than silently no-op.
void test_approximate_cov_requires_prepared_call()
{
  auto global_m                            = makeMapFromCloud(makeCloudWithViews(makeGridPts()));
  auto local_m                             = makeMapFromCloud(makeCloudWithViews(makeGridPts()));
  global_m.creationOptions.approximate_cov = true;

  mp2p_icp::MatchedPointWithCovList pairings;
  bool                              threw = false;
  try
  {
    global_m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), 1.0f, pairings);
  }
  catch (const std::exception&)
  {
    threw = true;
  }
  ASSERT_(threw);
}

// ── 29. approximate_cov (single active KF) matches exact mode ─────────────
// With exactly one active KF, the "merged submap" is identical to that KF's own
// global cloud, and covariances are computed from the very same within-KF
// neighborhood in both modes. So the two modes must produce numerically
// equivalent pairings (same count, same points, same covariances).
void test_approximate_cov_matches_exact_single_kf()
{
  constexpr float kDz      = 0.02f;
  constexpr float kMaxDist = 1.0f;

  auto global_pts = makeGridPts(0.f, 0.f, 0.f, 1.f);
  auto local_pts  = makeGridPts(kDz, 0.f, 0.f, 1.f);

  auto exact_m                             = makeMapFromCloud(makeCloudWithViews(global_pts));
  auto approx_m                            = makeMapFromCloud(makeCloudWithViews(global_pts));
  approx_m.creationOptions.approximate_cov = true;

  auto local_m1 = makeMapFromCloud(makeCloudWithViews(local_pts));
  auto local_m2 = makeMapFromCloud(makeCloudWithViews(local_pts));

  exact_m.creationOptions.use_view_direction_filter  = false;
  approx_m.creationOptions.use_view_direction_filter = false;

  exact_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());
  approx_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

  mp2p_icp::MatchedPointWithCovList exactPairings, approxPairings;
  exact_m.nn_search_cov2cov(local_m1, mrpt::poses::CPose3D::Identity(), kMaxDist, exactPairings);
  approx_m.nn_search_cov2cov(local_m2, mrpt::poses::CPose3D::Identity(), kMaxDist, approxPairings);

  ASSERT_EQUAL_(exactPairings.size(), approxPairings.size());
  ASSERT_EQUAL_(exactPairings.size(), global_pts.size());

  // Sort indices by local_idx so entries line up (TBB may reorder them),
  // rather than sorting the pairings themselves.
  std::vector<size_t> exactOrder(exactPairings.size());
  std::vector<size_t> approxOrder(approxPairings.size());
  std::iota(exactOrder.begin(), exactOrder.end(), 0);
  std::iota(approxOrder.begin(), approxOrder.end(), 0);

  const auto byLocalIdx = [](const auto& list)
  { return [&list](size_t i, size_t j) { return list[i].local_idx < list[j].local_idx; }; };
  std::sort(exactOrder.begin(), exactOrder.end(), byLocalIdx(exactPairings));
  std::sort(approxOrder.begin(), approxOrder.end(), byLocalIdx(approxPairings));

  for (size_t i = 0; i < exactPairings.size(); i++)
  {
    const auto& e = exactPairings[exactOrder[i]];
    const auto& a = approxPairings[approxOrder[i]];
    ASSERT_EQUAL_(e.local_idx, a.local_idx);
    ASSERT_NEAR_((e.local - a.local).norm(), 0.f, 1e-5f);
    ASSERT_NEAR_((e.global - a.global).norm(), 0.f, 1e-5f);
    ASSERT_NEAR_((e.cov_inv - a.cov_inv).norm(), 0.0f, 1e-3f);
  }
}

// ── 30. approximate_cov: distance threshold is still respected ────────────
void test_approximate_cov_distance_threshold_respected()
{
  auto global_pts = makeGridPts(0.f, 0.f, 0.f, 1.f);
  auto local_pts  = makeGridPts(5.f, 0.f, 0.f, 1.f);  // 5 m away: beyond any small threshold

  auto global_m = makeMapFromCloud(makeCloudWithViews(global_pts));
  auto local_m  = makeMapFromCloud(makeCloudWithViews(local_pts));

  global_m.creationOptions.approximate_cov           = true;
  global_m.creationOptions.use_view_direction_filter = false;
  global_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

  mp2p_icp::MatchedPointWithCovList pairings;
  global_m.nn_search_cov2cov(
      local_m, mrpt::poses::CPose3D::Identity(), /*max_search_distance=*/0.5f, pairings);

  ASSERT_EQUAL_(pairings.size(), 0UL);
}

// ── 31. approximate_cov with multiple active KFs picks the true closest ────
// Two well-separated keyframes (no overlap) are both in the active set. Each
// query point must pair with a point from ITS OWN nearby keyframe, proving the
// "N kd-tree queries, keep the best" logic correctly picks across keyframes
// rather than only ever using the first (or last) one queried.
void test_approximate_cov_multi_kf_picks_closest()
{
  constexpr float kDz      = 0.02f;
  constexpr float kMaxDist = 1.0f;
  constexpr float kKf1X    = 100.0f;  // far enough that the two grids never overlap

  mola::KeyframePointCloudMap m;
  m.creationOptions.k_correspondences_for_cov = 5;
  m.creationOptions.max_search_keyframes      = 2;
  m.creationOptions.approximate_cov           = true;
  m.creationOptions.use_view_direction_filter = false;

  auto obs0        = mrpt::obs::CObservationPointCloud::Create();
  obs0->pointcloud = makeCloudWithViews(makeGridPts(0.f));
  m.insertObservation(*obs0, mrpt::poses::CPose3D::Identity());

  auto obs1        = mrpt::obs::CObservationPointCloud::Create();
  obs1->pointcloud = makeCloudWithViews(makeGridPts(0.f));
  m.insertObservation(*obs1, mrpt::poses::CPose3D::FromXYZYawPitchRoll(kKf1X, 0, 0, 0, 0, 0));

  m.icp_get_prepared_as_global(mrpt::poses::CPose3D::FromXYZYawPitchRoll(kKf1X / 2, 0, 0, 0, 0, 0));

  // Local query cloud: one grid near KF0, one grid near KF1 (both offset by kDz).
  auto local_pts = makeGridPts(kDz, 0.f, 0.f, 1.f);
  for (const auto& p : makeGridPts(kDz, 0.f, 0.f, 1.f))
  {
    appendPt(local_pts, p[0] + kKf1X, p[1], p[2], p[3], p[4], p[5]);
  }
  auto local_m = makeMapFromCloud(makeCloudWithViews(local_pts));

  mp2p_icp::MatchedPointWithCovList pairings;
  m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), kMaxDist, pairings);

  // Every local point (near either KF) must find a close pairing in its own KF.
  ASSERT_EQUAL_(pairings.size(), local_pts.size());
  for (const auto& p : pairings)
  {
    const auto  diff = p.global - p.local;
    const float d2   = diff.sqrNorm();
    ASSERT_NEAR_(d2, kDz * kDz, 1e-4f);
  }
}

// ── Points that are not finite ─────────────────────────────────────────────

/// A cloud, and the same one with points that are not finite among its own. One of each
/// `oppositeViews` points is seen from below, if not zero, and so are the invalid ones.
struct CloudWithInvalidPoints
{
  std::vector<std::array<float, 6>> valid;
  std::vector<std::array<float, 6>> all;
  size_t                            numOpposite = 0;

  explicit CloudWithInvalidPoints(float z0, size_t oppositeViews = 0)
  {
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    constexpr float inf = std::numeric_limits<float>::infinity();

    for (auto p : makeGridPts(z0))
    {
      // Not flat, and dense enough to have neighbors, so each point has its own covariance:
      p[2] += 0.2f * std::sin(p[0] + 2 * p[1]);
      p[0] *= 0.25f;
      p[1] *= 0.25f;

      const float bad = valid.size() % 2 == 0 ? nan : inf;
      switch (valid.size() % 5)
      {
        case 0:
          appendPt(all, bad, p[1], p[2], 0.f, 0.f, -1.f);
          break;
        case 1:
          appendPt(all, p[0], bad, p[2], 0.f, 0.f, -1.f);
          break;
        case 2:
          appendPt(all, p[0], p[1], bad, 0.f, 0.f, -1.f);
          appendPt(all, bad, bad, bad, 0.f, 0.f, -1.f);
          break;
        default:
          break;
      }
      if (oppositeViews != 0 && valid.size() % oppositeViews == 0)
      {
        p[5] = -1.f;
        numOpposite++;
      }
      valid.push_back(p);
      all.push_back(p);
    }
  }
};

mp2p_icp::MatchedPointWithCovList pairCov2Cov(
    mola::KeyframePointCloudMap& global, const mola::KeyframePointCloudMap& local, bool approximate,
    const mp2p_icp::MatchingDistanceProfile& maxDist = mp2p_icp::MatchingDistanceProfile(1.0f))
{
  global.creationOptions.approximate_cov           = approximate;
  global.creationOptions.use_view_direction_filter = true;
  global.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

  mp2p_icp::MatchedPointWithCovList pairings;
  global.nn_search_cov2cov(local, mrpt::poses::CPose3D::Identity(), maxDist, pairings);
  return pairings;
}

void assertSamePairings(
    const mp2p_icp::MatchedPointWithCovList& a, const mp2p_icp::MatchedPointWithCovList& b)
{
  ASSERT_EQUAL_(a.size(), b.size());
  ASSERT_GT_(a.size(), 2U);
  // Otherwise, comparing the covariances would not tell anything:
  ASSERT_(!(b[0].cov_inv == b[1].cov_inv));

  for (size_t i = 0; i < a.size(); i++)
  {
    ASSERT_EQUAL_(a[i].local_idx, b[i].local_idx);
    ASSERT_EQUAL_(a[i].global_idx, b[i].global_idx);
    ASSERT_(a[i].local == b[i].local);
    ASSERT_(a[i].global == b[i].global);
    ASSERT_(a[i].cov_inv == b[i].cov_inv);
  }
}

// Keyframes leave these points out, in the local map or in the reference: the pairings are those of
// the clouds without them, and the rest of the fields of the points, as the view vectors, are kept.
// Also if the sensor is not at the robot origin, and if the matching distance depends on the range,
// which is not finite for them either.
void test_invalid_points()
{
  const CloudWithInvalidPoints global(0.f);
  const CloudWithInvalidPoints local(0.05f, 7);

  for (const auto& sensorPose :
       {mrpt::poses::CPose3D::Identity(), mrpt::poses::CPose3D(0.1, 0.0, 0.3, 0.2, 0.1, 0.0)})
  {
    const auto makeMap = [&sensorPose](const std::vector<std::array<float, 6>>& pts)
    {
      mrpt::obs::CObservationPointCloud obs;
      obs.sensorPose = sensorPose;
      obs.pointcloud = makeCloudWithViews(pts);

      mola::KeyframePointCloudMap m;
      m.creationOptions.k_correspondences_for_cov = 5;
      m.insertObservation(obs, mrpt::poses::CPose3D::Identity());
      return m;
    };

    for (const bool approximate : {false, true})
    {
      for (const auto& maxDist :
           {mp2p_icp::MatchingDistanceProfile(1.0f),
            mp2p_icp::MatchingDistanceProfile(0.8f, 1.2f, 2.0f, 1.0f),
            mp2p_icp::MatchingDistanceProfile(1e20f)})  // without limit: its square is infinite
      {
        auto       globalValid = makeMap(global.valid);
        auto       globalAll   = makeMap(global.all);
        const auto localValid  = makeMap(local.valid);
        const auto localAll    = makeMap(local.all);

        const auto expected = pairCov2Cov(globalValid, localValid, approximate, maxDist);
        ASSERT_EQUAL_(expected.size(), local.valid.size() - local.numOpposite);

        assertSamePairings(pairCov2Cov(globalValid, localAll, approximate, maxDist), expected);
        assertSamePairings(pairCov2Cov(globalAll, localValid, approximate, maxDist), expected);
      }
    }
  }
}

// The cloud of an observation may be in use elsewhere: it is never modified, and it is only copied
// if there is something to leave out.
void test_invalid_points_do_not_change_observation()
{
  const CloudWithInvalidPoints pts(0.f);

  for (const bool withInvalid : {false, true})
  {
    const auto& cloudPts = withInvalid ? pts.all : pts.valid;
    const auto  cloud    = makeCloudWithViews(cloudPts);

    const auto useCountBefore = cloud.use_count();
    const auto m              = makeMapFromCloud(cloud);
    ASSERT_EQUAL_(m.point_count(), pts.valid.size());
    ASSERT_EQUAL_(cloud.use_count(), useCountBefore + (withInvalid ? 0 : 1));

    ASSERT_EQUAL_(cloud->size(), cloudPts.size());
    for (size_t i = 0; i < cloudPts.size(); i++)
    {
      mrpt::math::TPoint3Df p;
      cloud->getPointFast(i, p.x, p.y, p.z);
      for (int c = 0; c < 3; c++)
      {
        const float expected = cloudPts[i][c];
        ASSERT_(std::isnan(expected) ? std::isnan(p[c]) : p[c] == expected);
      }
    }
  }
}

// Clouds with one or two points, maybe since the others are not finite, have isotropic covariances:
void test_covariances_of_few_points()
{
  const CloudWithInvalidPoints pts(0.f);

  for (const size_t numValid : {1U, 2U})
  {
    std::vector<std::array<float, 6>> few(pts.valid.begin(), pts.valid.begin() + numValid);
    appendPt(few, 0.f, std::numeric_limits<float>::quiet_NaN(), 0.f, 0.f, 0.f, 1.f);

    const auto local = makeMapFromCloud(makeCloudWithViews(few));
    for (const bool approximate : {false, true})
    {
      auto       global   = makeMapFromCloud(makeCloudWithViews(few));
      const auto pairings = pairCov2Cov(global, local, approximate);
      ASSERT_EQUAL_(pairings.size(), numValid);
      for (const auto& p : pairings)
      {
        // (I + I)^{-1}
        for (int r = 0; r < 3; r++)
        {
          for (int c = 0; c < 3; c++)
          {
            ASSERT_NEAR_(p.cov_inv(r, c), r == c ? 0.5f : 0.f, 1e-6f);
          }
        }
      }
    }
  }
}

// Files may have maps that kept these points, maybe with their k-d trees and covariances, which are
// then not those of the points that are left.
void test_load_map_with_invalid_points()
{
  constexpr float nan = std::numeric_limits<float>::quiet_NaN();

  // Points that are not valid in the file:
  const auto isInvalid = [](size_t i) { return i % 4 == 1; };

  const auto                        pts      = CloudWithInvalidPoints(0.f).valid;
  const auto                        otherPts = CloudWithInvalidPoints(0.05f).valid;
  std::vector<std::array<float, 6>> validPts;
  for (size_t i = 0; i < pts.size(); i++)
  {
    if (!isInvalid(i))
    {
      validPts.push_back(pts[i]);
    }
  }

  for (const bool baked : {false, true})
  {
    for (const bool approximate : {false, true})
    {
      // The keyframe shares this cloud, so changing it later gives a map as those of these files:
      const auto cloud                            = makeCloudWithViews(pts);
      auto       saved                            = makeMapFromCloud(cloud);
      saved.creationOptions.serialize_kdtrees     = baked;
      saved.creationOptions.serialize_covariances = baked;
      for (size_t i = 0; i < pts.size(); i++)
      {
        if (isInvalid(i))
        {
          cloud->setPointFast(i, i % 8 == 1 ? nan : pts[i][0], nan, pts[i][2]);
        }
      }
      ASSERT_EQUAL_(saved.point_count(), pts.size());

      mrpt::io::CMemoryStream buf;
      auto                    ar = mrpt::serialization::archiveFrom(buf);
      ar << saved;
      buf.Seek(0);
      mola::KeyframePointCloudMap loaded;
      ar >> loaded;

      ASSERT_EQUAL_(loaded.point_count(), validPts.size());

      // As the reference, and as the local map:
      auto valid = makeMapFromCloud(makeCloudWithViews(validPts));
      auto other = makeMapFromCloud(makeCloudWithViews(otherPts));
      assertSamePairings(
          pairCov2Cov(loaded, other, approximate), pairCov2Cov(valid, other, approximate));

      const auto pairings = pairCov2Cov(other, loaded, approximate);
      ASSERT_EQUAL_(pairings.size(), validPts.size());
      assertSamePairings(pairings, pairCov2Cov(other, valid, approximate));
    }
  }
}

/// A cloud that writes the points of another one instead of its own.
class CloudSavedAsAnother : public mrpt::maps::CSimplePointsMap
{
 public:
  explicit CloudSavedAsAnother(const std::vector<std::array<float, 6>>& pts)
  {
    for (const auto& p : pts)
    {
      insertPointFast(p[0], p[1], p[2]);
    }
    mark_as_modified();
  }

  std::shared_ptr<CloudSavedAsAnother> savedAs;

 protected:
  void serializeTo(mrpt::serialization::CArchive& out) const override
  {
    const CloudSavedAsAnother& saved = savedAs ? *savedAs : *this;
    saved.mrpt::maps::CSimplePointsMap::serializeTo(out);
  }
};

// The covariances of a file are not used if some points are left out, even if there are as many as
// points left: they are not known to be theirs.
void test_load_covariances_with_invalid_points()
{
  const CloudWithInvalidPoints pts(0.f);

  // The covariances in the file are those of other points, on a slope:
  auto slope = pts.valid;
  for (auto& p : slope)
  {
    p[2] = p[0];
  }
  const auto cloud = std::make_shared<CloudSavedAsAnother>(slope);
  cloud->savedAs   = std::make_shared<CloudSavedAsAnother>(pts.all);

  auto saved                                  = makeMapFromCloud(cloud);
  saved.creationOptions.serialize_covariances = true;

  mrpt::io::CMemoryStream buf;
  auto                    ar = mrpt::serialization::archiveFrom(buf);
  ar << saved;
  buf.Seek(0);
  mola::KeyframePointCloudMap loaded;
  ar >> loaded;
  ASSERT_EQUAL_(loaded.point_count(), pts.valid.size());

  const auto valid = makeMapFromCloud(std::make_shared<CloudSavedAsAnother>(pts.valid));
  auto       other = makeMapFromCloud(makeCloudWithViews(CloudWithInvalidPoints(0.05f).valid));
  for (const bool approximate : {false, true})
  {
    const auto pairings = pairCov2Cov(other, loaded, approximate);
    ASSERT_EQUAL_(pairings.size(), pts.valid.size());
    assertSamePairings(pairings, pairCov2Cov(other, valid, approximate));
  }
}

// Nothing is closest to a point that is not finite, or so far that the distance overflows.
void test_single_search_without_result()
{
  constexpr float nan = std::numeric_limits<float>::quiet_NaN();
  constexpr float inf = std::numeric_limits<float>::infinity();

  float    distSqr = 0;
  uint64_t idx     = 0;

  auto m = makeMapFromCloud(makeCloudWithViews(makeGridPts()));
  m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

  mrpt::math::TPoint3Df result3D;
  mrpt::math::TPoint2Df result2D;
  for (const float bad : {nan, inf, -inf, 1e25f, -1e25f})
  {
    ASSERT_(!m.nn_single_search({bad, bad, bad}, result3D, distSqr, idx));
    ASSERT_(!m.nn_single_search({0.f, bad, 0.f}, result3D, distSqr, idx));
    ASSERT_(!m.nn_single_search({bad, bad}, result2D, distSqr, idx));
    ASSERT_(!m.nn_single_search({0.f, bad}, result2D, distSqr, idx));
  }

  // Others are found, also from far away:
  ASSERT_(m.nn_single_search({1.1f, 0.5f, 0.2f}, result3D, distSqr, idx));
  ASSERT_(result3D == mrpt::math::TPoint3Df(1.f, 0.5f, 0.f));
  ASSERT_NEAR_(distSqr, 0.05f, 1e-5f);
  ASSERT_EQUAL_(idx, 23U);
  ASSERT_(m.nn_single_search({1.1f, 0.5f}, result2D, distSqr, idx));
  ASSERT_(result2D == mrpt::math::TPoint2Df(1.f, 0.5f));
  ASSERT_NEAR_(distSqr, 0.01f, 1e-5f);
  ASSERT_EQUAL_(idx, 23U);
  ASSERT_(m.nn_single_search({1e15f, 0.f, 0.f}, result3D, distSqr, idx));

  // A map without points:
  auto empty = makeMapFromCloud(makeCloudWithViews({}));
  empty.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());
  ASSERT_(!empty.nn_single_search({0.f, 0.f, 0.f}, result3D, distSqr, idx));
  ASSERT_(!empty.nn_single_search({0.f, 0.f}, result2D, distSqr, idx));
}

// A sensor may give a cloud in which all the points are invalid: that keyframe is skipped.
void test_keyframe_without_valid_points()
{
  constexpr float nan = std::numeric_limits<float>::quiet_NaN();
  constexpr float kDz = 0.02f;

  std::vector<std::array<float, 6>> invalid = makeGridPts();
  for (auto& p : invalid)
  {
    p[1] = nan;
  }
  const auto local_m = makeMapFromCloud(makeCloudWithViews(makeGridPts(kDz)));

  for (const bool approximate : {false, true})
  {
    for (const bool withOther : {false, true})
    {
      mola::KeyframePointCloudMap m;
      m.creationOptions.k_correspondences_for_cov = 5;
      m.creationOptions.max_search_keyframes      = 2;
      m.creationOptions.approximate_cov           = approximate;
      m.creationOptions.use_view_direction_filter = false;

      auto obs0        = mrpt::obs::CObservationPointCloud::Create();
      obs0->pointcloud = makeCloudWithViews(invalid);
      m.insertObservation(*obs0, mrpt::poses::CPose3D::Identity());
      if (withOther)
      {
        auto obs1        = mrpt::obs::CObservationPointCloud::Create();
        obs1->pointcloud = makeCloudWithViews(makeGridPts());
        m.insertObservation(*obs1, mrpt::poses::CPose3D::FromTranslation(0.001, 0, 0));
      }
      m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

      mp2p_icp::MatchedPointWithCovList pairings;
      m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), 1.0f, pairings);
      ASSERT_EQUAL_(pairings.size(), withOther ? 30U : 0U);
    }
  }
}

// ── 32. approximate_cov: view-direction filter still applies ──────────────
// Same scenario as test_view_filter_rejects_opposite_view_pairs(), but with
// approximate_cov=true and a single active KF, confirming the filter logic is
// preserved by the per-KF code path.
void test_approximate_cov_view_filter_rejects_opposite_view_pairs()
{
  constexpr float kDz      = 0.02f;
  constexpr float kMaxDist = 1.0f;
  constexpr float kTrapX   = 10.0f;
  constexpr float kGoodX   = 20.0f;

  auto global_pts = makeGridPts(0.f, 0.f, 0.f, 1.f);
  appendPt(global_pts, kTrapX, 0.f, 0.f, 0.f, 0.f, -1.f);  // P_bad: back-face
  appendPt(global_pts, kGoodX, 0.f, 0.f, 0.f, 0.f, +1.f);  // P_good: front-face
  const size_t totalPts = global_pts.size();  // 32

  auto local_pts = makeGridPts(kDz, 0.f, 0.f, 1.f);
  appendPt(local_pts, kTrapX, 0.f, kDz, 0.f, 0.f, +1.f);  // Q_trap: front-face
  appendPt(local_pts, kGoodX, 0.f, kDz, 0.f, 0.f, +1.f);  // Q_good: front-face
  ASSERT_EQUAL_(local_pts.size(), totalPts);

  auto global_m = makeMapFromCloud(makeCloudWithViews(global_pts));
  auto local_m  = makeMapFromCloud(makeCloudWithViews(local_pts));

  global_m.creationOptions.approximate_cov = true;
  global_m.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());

  // ---- filter ON (default 120°) ----
  global_m.creationOptions.use_view_direction_filter = true;
  global_m.creationOptions.max_view_angle_deg        = 120.0;
  {
    mp2p_icp::MatchedPointWithCovList pairings;
    global_m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), kMaxDist, pairings);
    ASSERT_EQUAL_(pairings.size(), totalPts - 1);
  }

  // ---- filter OFF ----
  global_m.creationOptions.use_view_direction_filter = false;
  {
    mp2p_icp::MatchedPointWithCovList pairings;
    global_m.nn_search_cov2cov(local_m, mrpt::poses::CPose3D::Identity(), kMaxDist, pairings);
    ASSERT_EQUAL_(pairings.size(), totalPts);
  }
}

// ── 33. Toggling approximate_cov forces a rebuild even if the KF selection
//        (active set) does not change ────────────────────────────────────
// icp_get_prepared_as_global() early-returns when the active-KF-set selection
// is unchanged. This must NOT short-circuit a switch between exact/approximate
// mode, or nn_search_cov2cov() would use a stale cache built under the other
// mode. Toggle the flag with the very same query pose (so the KF selection is
// identical) and check both modes still work right after the switch.
void test_approximate_cov_mode_switch_invalidates_cache()
{
  constexpr float kDz      = 0.02f;
  constexpr float kMaxDist = 1.0f;

  auto global_pts = makeGridPts(0.f, 0.f, 0.f, 1.f);
  auto local_pts  = makeGridPts(kDz, 0.f, 0.f, 1.f);

  auto global_m = makeMapFromCloud(makeCloudWithViews(global_pts));
  global_m.creationOptions.use_view_direction_filter = false;

  const auto pose = mrpt::poses::CPose3D::Identity();

  // Start in exact mode.
  global_m.icp_get_prepared_as_global(pose);
  {
    auto                              local_m = makeMapFromCloud(makeCloudWithViews(local_pts));
    mp2p_icp::MatchedPointWithCovList pairings;
    global_m.nn_search_cov2cov(local_m, pose, kMaxDist, pairings);
    ASSERT_EQUAL_(pairings.size(), global_pts.size());
  }

  // Switch to approximate mode with the SAME pose (same KF selection).
  global_m.creationOptions.approximate_cov = true;
  global_m.icp_get_prepared_as_global(pose);
  {
    auto                              local_m = makeMapFromCloud(makeCloudWithViews(local_pts));
    mp2p_icp::MatchedPointWithCovList pairings;
    global_m.nn_search_cov2cov(local_m, pose, kMaxDist, pairings);
    ASSERT_EQUAL_(pairings.size(), global_pts.size());
  }

  // Switch back to exact mode, again with the same pose.
  global_m.creationOptions.approximate_cov = false;
  global_m.icp_get_prepared_as_global(pose);
  {
    auto                              local_m = makeMapFromCloud(makeCloudWithViews(local_pts));
    mp2p_icp::MatchedPointWithCovList pairings;
    global_m.nn_search_cov2cov(local_m, pose, kMaxDist, pairings);
    ASSERT_EQUAL_(pairings.size(), global_pts.size());
  }
}
}  // namespace

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------
// ── 25b. a baked KD-tree from another nanoflann version does not lose the map ──
// The baked index blob is only valid for the exact nanoflann version that wrote
// it. Loading a map baked by another version must still work, rebuilding the
// index instead of throwing.
void test_kdtree_serialization_incompatible_index()
{
  auto m = makeMapFromCloud(makeCloudWithViews(makeGridPts(0.f, 0.f, 0.f, 1.f, 10, 10)));
  m.creationOptions.serialize_kdtrees = true;

  mrpt::io::CMemoryStream buf;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar << m;
  }

  // Bump the version field that follows the nanoflann index magic number
  // ("NLFN", little endian), as if the blob came from another release.
  auto*        data  = reinterpret_cast<uint8_t*>(buf.getRawBufferData());
  const size_t len   = buf.getTotalBytesCount();
  bool         found = false;
  for (size_t i = 0; i + 8 <= len && !found; i++)
  {
    if (data[i] == 0x4E && data[i + 1] == 0x4C && data[i + 2] == 0x46 && data[i + 3] == 0x4E)
    {
      data[i + 4] ^= 0x01;
      found = true;
    }
  }
  ASSERT_(found);
  buf.Seek(0);

  mola::KeyframePointCloudMap m2;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar >> m2;
  }
  ASSERT_EQUAL_(m2.point_count(), m.point_count());

  m2.creationOptions.max_search_keyframes = 1;
  m2.icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());
  mrpt::math::TPoint3Df query{0.f, 0.f, 0.f};
  mrpt::math::TPoint3Df result;
  float                 dsqr = 0;
  uint64_t              idx  = 0;
  ASSERT_(m2.nn_single_search(query, result, dsqr, idx));
  ASSERT_LT_(dsqr, 4.0f);
}

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
  try
  {
    std::cout << "test_basic_ops ...\n";
    test_basic_ops();

    std::cout << "test_as_points_map ...\n";
    test_as_points_map();

    std::cout << "test_copy_while_preparing_icp ...\n";
    test_copy_while_preparing_icp();

    std::cout << "test_clear ...\n";
    test_clear();

    std::cout << "test_bounding_box ...\n";
    test_bounding_box();

    std::cout << "test_point_count_multi_kf ...\n";
    test_point_count_multi_kf();

    std::cout << "test_merge_with ...\n";
    test_merge_with();

    std::cout << "test_creation_options_roundtrip ...\n";
    test_creation_options_roundtrip();

    std::cout << "test_serialization_roundtrip ...\n";
    test_serialization_roundtrip();

    std::cout << "test_nn_pairings_formed_no_view_filter ...\n";
    test_nn_pairings_formed_no_view_filter();

    std::cout << "test_pairing_indices_consistent ...\n";
    test_pairing_indices_consistent();

    std::cout << "test_pairing_order_is_canonical ...\n";
    test_pairing_order_is_canonical();

    std::cout << "test_distance_threshold_respected ...\n";
    test_distance_threshold_respected();

    std::cout << "test_view_filter_rejects_opposite_view_pairs ...\n";
    test_view_filter_rejects_opposite_view_pairs();
    test_view_filter_surface_side();

    std::cout << "test_view_filter_accepts_aligned_views ...\n";
    test_view_filter_accepts_aligned_views();

    std::cout << "test_view_filter_angle_threshold_boundary ...\n";
    test_view_filter_angle_threshold_boundary();

    std::cout << "test_view_filter_graceful_when_no_view_fields ...\n";
    test_view_filter_graceful_when_no_view_fields();

    std::cout << "test_view_filter_with_rotated_local_frame ...\n";
    test_view_filter_with_rotated_local_frame();

    std::cout << "test_view_filter_heading_sweep_pairing_accepted ...\n";
    test_view_filter_heading_sweep_pairing_accepted();

    std::cout << "test_view_filter_global_keyframe_heading_sweep ...\n";
    test_view_filter_global_keyframe_heading_sweep();

    std::cout << "test_kf_pose_plumbing ...\n";
    test_kf_pose_plumbing();

    std::cout << "test_default_creation_options ...\n";
    test_default_creation_options();

    std::cout << "test_regroup_reduces_keyframes ...\n";
    test_regroup_reduces_keyframes();

    std::cout << "test_regroup_single_kf_coverage ...\n";
    test_regroup_single_kf_coverage();

    std::cout << "test_regroup_empty ...\n";
    test_regroup_empty();

    std::cout << "test_regroup_serialization_roundtrip ...\n";
    test_regroup_serialization_roundtrip();

    std::cout << "test_regroup_decimation_preserves_views ...\n";
    test_regroup_decimation_preserves_views();

    std::cout << "test_kdtree_serialization_roundtrip ...\n";
    test_kdtree_serialization_roundtrip();

    std::cout << "test_kdtree_serialization_incompatible_index ...\n";
    test_kdtree_serialization_incompatible_index();

    std::cout << "test_covariance_serialization_roundtrip ...\n";
    test_covariance_serialization_roundtrip();

    std::cout << "test_viz_color_by_kf ...\n";
    test_viz_color_by_kf();

    std::cout << "test_approximate_cov_option_roundtrip ...\n";
    test_approximate_cov_option_roundtrip();

    std::cout << "test_approximate_cov_requires_prepared_call ...\n";
    test_approximate_cov_requires_prepared_call();

    std::cout << "test_approximate_cov_matches_exact_single_kf ...\n";
    test_approximate_cov_matches_exact_single_kf();

    std::cout << "test_approximate_cov_distance_threshold_respected ...\n";
    test_approximate_cov_distance_threshold_respected();

    std::cout << "test_approximate_cov_multi_kf_picks_closest ...\n";
    test_approximate_cov_multi_kf_picks_closest();

    std::cout << "test_approximate_cov_view_filter_rejects_opposite_view_pairs ...\n";
    test_approximate_cov_view_filter_rejects_opposite_view_pairs();

    std::cout << "test_approximate_cov_mode_switch_invalidates_cache ...\n";
    test_approximate_cov_mode_switch_invalidates_cache();

    std::cout << "test_invalid_points ...\n";
    test_invalid_points();

    std::cout << "test_invalid_points_do_not_change_observation ...\n";
    test_invalid_points_do_not_change_observation();

    std::cout << "test_covariances_of_few_points ...\n";
    test_covariances_of_few_points();

    std::cout << "test_load_map_with_invalid_points ...\n";
    test_load_map_with_invalid_points();

    std::cout << "test_load_covariances_with_invalid_points ...\n";
    test_load_covariances_with_invalid_points();

    std::cout << "test_single_search_without_result ...\n";
    test_single_search_without_result();

    std::cout << "test_keyframe_without_valid_points ...\n";
    test_keyframe_without_valid_points();

    std::cout << "\nAll tests passed.\n";
  }
  catch (std::exception& e)
  {
    std::cerr << e.what() << "\n";
    return 1;
  }
  return 0;
}
