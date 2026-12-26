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
 * @file   view_direction_test.h
 * @brief  The per-pair view-direction test shared by the cov-to-cov map classes
 * @author Jose Luis Blanco Claraco
 * @date   Sep 29, 2026
 */
#pragma once

#include <mola_metric_maps/ViewDirectionFilter.h>
#include <mrpt/core/bits_math.h>

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstddef>

namespace mola::internal
{
/** Decides whether a cov-to-cov pair must be rejected from the view directions
 *  of its two points, as configured by a ViewDirectionFilter mode.
 *
 *  Both view vectors, and the covariance of the matched map point, must be
 *  given in the same frame (whichever is cheaper for the caller), which must
 *  be the map frame in SurfaceSideGravityAligned mode, since it reads their z
 *  components as the vertical.
 */
class ViewDirectionTest
{
 public:
  /** `enabled` is the classes' `use_view_direction_filter` master switch. A
   *  MaxAngle threshold of 180 deg or more rejects nothing, so it is reported
   *  as inactive. */
  ViewDirectionTest(bool enabled, ViewDirectionFilter mode, double maxViewAngleDeg)
  {
    const double maxAngle = std::clamp(maxViewAngleDeg, 0.0, 180.0);

    mode_ = enabled ? mode : ViewDirectionFilter::None;
    if (mode_ == ViewDirectionFilter::MaxAngle && maxAngle >= 180.0)
    {
      mode_ = ViewDirectionFilter::None;
    }
    // cos() decreases monotonically on [0, 180] deg, so "angle > max" is "dot < cos(max)":
    cosThreshold_ = static_cast<float>(std::cos(mrpt::DEG2RAD(maxAngle)));
  }

  [[nodiscard]] ViewDirectionFilter mode() const { return mode_; }

  /// Whether the test can reject anything at all.
  [[nodiscard]] bool active() const { return mode_ != ViewDirectionFilter::None; }

  /// Whether rejects() needs the covariance of the matched map point.
  [[nodiscard]] bool needsCovariance() const
  {
    return mode_ == ViewDirectionFilter::SurfaceSide ||
           mode_ == ViewDirectionFilter::SurfaceSideGravityAligned;
  }

  /** True if the pair must be rejected. `covMap` is only read in the
   *  SurfaceSide modes, and so is `isFlat`: a callable returning whether the raw (not
   *  regularized) neighborhood of the matched map point is flat, invoked only
   *  for a pair the side test would otherwise reject. A zero (missing)
   *  direction on either side never rejects.
   *
   *  The flatness check is needed because the stored covariances are
   *  plane-regularized: every one that is not the isotropic fallback looks
   *  like a plane, including those of foliage, edges or poles, whose "normal"
   *  says nothing about which side a view comes from. */
  template <class IsFlatFn>
  [[nodiscard]] bool rejects(
      const Eigen::Vector3f& vQuery, const Eigen::Vector3f& vMap, const Eigen::Matrix3f* covMap,
      IsFlatFn&& isFlat) const
  {
    constexpr float MIN_SQR_NORM = 0.25f;  // unit vectors when present
    if (!active() || vQuery.squaredNorm() < MIN_SQR_NORM || vMap.squaredNorm() < MIN_SQR_NORM)
    {
      return false;
    }

    if (mode_ == ViewDirectionFilter::MaxAngle)
    {
      // Written out rather than Eigen's dot(), to keep the exact float
      // evaluation order the map classes used before this was shared:
      const float dot = vQuery.x() * vMap.x() + vQuery.y() * vMap.y() + vQuery.z() * vMap.z();
      return dot < cosThreshold_;
    }

    const bool zIsUp = mode_ == ViewDirectionFilter::SurfaceSideGravityAligned;
    if (!zIsUp && mustBeSameSide(vQuery, vMap))
    {
      return false;
    }
    return covMap != nullptr && seenFromOppositeSides(*covMap, vQuery, vMap, zIsUp) && isFlat();
  }

  /// Overload for the modes that need neither covariance nor flatness.
  [[nodiscard]] bool rejects(const Eigen::Vector3f& vQuery, const Eigen::Vector3f& vMap) const
  {
    return rejects(vQuery, vMap, nullptr, [] { return true; });
  }

  /** Whether seenFromOppositeSides(), without `zIsUp`, is false for any
   *  covariance. It asks for |v.n| > MIN_ABS_COS on both views, with opposite
   *  signs, which bounds v1.v2 from above: two similar enough views are told
   *  without the eigen-decomposition that gives the normal n. */
  [[nodiscard]] static bool mustBeSameSide(const Eigen::Vector3f& v1, const Eigen::Vector3f& v2)
  {
    constexpr float MIN_COS2 = MIN_ABS_COS * MIN_ABS_COS;
    constexpr float MARGIN   = 1e-3f;  // for the rounding errors, here and in n

    // v1.v2 <= -MIN_COS2 + |t1|*|t2|, with t the part of v along the surface:
    const float b = v1.dot(v2) + MIN_COS2 - MARGIN;
    return b > 0 && b * b > (v1.squaredNorm() - MIN_COS2) * (v2.squaredNorm() - MIN_COS2);
  }

  /** True if two view directions see the surface of a point with covariance
   *  `cov` from opposite sides, both clearly (not near grazing incidence). A
   *  covariance without a clear normal (not plane-shaped) never qualifies.
   *  If `zIsUp` (the frame of the arguments has its +z axis pointing up), on a
   *  near-horizontal surface the side of views steeper than the surface is
   *  taken from the sign of their z components instead, see
   *  ViewDirectionFilter::SurfaceSideGravityAligned. */
  [[nodiscard]] static bool seenFromOppositeSides(
      const Eigen::Matrix3f& cov, const Eigen::Vector3f& v1, const Eigen::Vector3f& v2, bool zIsUp)
  {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es;
    es.computeDirect(cov);
    const Eigen::Vector3f& ev = es.eigenvalues();  // ascending
    if (!(ev(0) < 0.1f * ev(1)))
    {
      return false;
    }

    const Eigen::Vector3f n = es.eigenvectors().col(0);

    // On a near-horizontal surface (tilt under ~26 deg), a view steeper than
    // the surface's own tilt sees it from the side given by the sign of its z
    // component, whatever its azimuth. Requiring that, plus a ~1.7 deg margin
    // for the error in the tilt, judges views much closer to the plane than
    // the test below, e.g. a floor seen at grazing incidence. Other views
    // fall back to that test.
    constexpr float MIN_ABS_NORMAL_Z = 0.9f;
    constexpr float SIN_MARGIN       = 0.03f;
    constexpr float COS_MARGIN       = 0.99955f;  // sqrt(1 - SIN_MARGIN^2)
    if (zIsUp && std::abs(n.z()) > MIN_ABS_NORMAL_Z)
    {
      // sin(tilt + margin):
      const float sinTilt  = std::sqrt(std::max(0.0f, 1.0f - n.z() * n.z()));
      const float minAbsVz = sinTilt * COS_MARGIN + std::abs(n.z()) * SIN_MARGIN;
      if (std::abs(v1.z()) > minAbsVz && std::abs(v2.z()) > minAbsVz)
      {
        return (v1.z() > 0) != (v2.z() > 0);
      }
    }

    const float s1 = v1.dot(n);
    const float s2 = v2.dot(n);

    return std::abs(s1) > MIN_ABS_COS && std::abs(s2) > MIN_ABS_COS && (s1 > 0) != (s2 > 0);
  }

  /** Whether the `n` points given by `pointAt(i)` (an Eigen::Vector3d each)
   *  lie close to a plane: smallest scatter eigenvalue under a tenth of the
   *  middle one. Fewer than 3 points never qualify. */
  template <class PointAtFn>
  [[nodiscard]] static bool neighborhoodIsFlat(std::size_t n, PointAtFn&& pointAt)
  {
    if (n < 3)
    {
      return false;
    }
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < n; i++)
    {
      mean += pointAt(i);
    }
    mean /= static_cast<double>(n);

    Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
    for (std::size_t i = 0; i < n; i++)
    {
      const Eigen::Vector3d d = pointAt(i) - mean;
      scatter += d * d.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(scatter);
    return es.eigenvalues()(0) < 0.1 * es.eigenvalues()(1);
  }

 private:
  /// |v.n| below this is a view within ~14.5 deg of the surface plane, where
  /// an error in the normal can flip the sign. A laxer 0.1 (~6 deg) was
  /// measured to destabilize some hand-held runs:
  static constexpr float MIN_ABS_COS = 0.25f;

  ViewDirectionFilter mode_         = ViewDirectionFilter::None;
  float               cosThreshold_ = -1.0f;
};

}  // namespace mola::internal
