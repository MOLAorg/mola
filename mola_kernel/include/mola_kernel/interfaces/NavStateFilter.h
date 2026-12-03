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
 * @file   NavStateFilter.h
 * @brief  Virtual base class for navigation state estimation algorithms.
 * @author Jose Luis Blanco Claraco
 * @date   Jan 22, 2024
 */
#pragma once

#include <mola_kernel/Georeferencing.h>
#include <mola_kernel/interfaces/ExecutableBase.h>
#include <mola_kernel/interfaces/RawDataConsumer.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/core/Clock.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/math/TTwist3D.h>
#include <mrpt/obs/obs_frwds.h>
#include <mrpt/poses/CPose3DInterpolator.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>
#include <mrpt/poses/CPose3DPDFGaussianInf.h>
#include <mrpt/system/COutputLogger.h>
#include <mrpt/topography/data_types.h>

#include <future>
#include <optional>
#include <set>
#include <string>

#pragma once

namespace mola
{
/** The state returned by NavStateFilter
 *
 * \ingroup mola_kernel_interfaces_grp */
struct NavState
{
  NavState() = default;

  /** SE(3) pose estimation, including information matrix, given
   *  in the requested frame_id.
   */
  mrpt::poses::CPose3DPDFGaussianInf pose;

  /** Linear and angular velocity estimation, given in the local vehicle
   *  frame. */
  mrpt::math::TTwist3D twist;

  /** Inverse covariance matrix (information) of twist,
   *  with variable order in the matrix: [vx vy vz wx wy wz]
   */
  mrpt::math::CMatrixDouble66 twist_inv_cov;

  std::string asString() const;
};

/** The direction of gravity estimated by a NavStateFilter, see
 *  NavStateFilter::estimated_gravity_up().
 *
 * \ingroup mola_kernel_interfaces_grp */
struct GravityUpEstimate
{
  GravityUpEstimate() = default;

  /** Unit vector pointing up (opposite to gravity), in the requested frame. */
  mrpt::math::TVector3D up = {0, 0, 1};

  /** Standard deviation [rad] of the direction of `up` (the largest one of its
   *  two tilt axes). */
  double sigma = 0;

  /** Time of the newest data the estimate is based on. */
  mrpt::Clock::time_point timestamp;
};

/** Virtual API for kinematic state filtering algorithms,
 *  fusing information from multiple odometry or twist sources, IMU, GNSS, etc.
 *
 *  Refer to the "state estimation section"
 *  in [the docs](https://docs.mola-slam.org/)
 *
 * \ingroup mola_kernel_interfaces_grp */
class NavStateFilter : public mola::ExecutableBase, public RawDataConsumer
{
 public:
  NavStateFilter();

  /** Resets the estimator state to an initial state */
  virtual void reset() = 0;

  /** initialize(): loads "raw_data_source".
   * If reimplemented in a derived class, remember to call the base class.
   */
  void initialize(const Yaml& cfg) override;

  /** Integrates new SE(3) pose estimation of the vehicle wrt a given
   * frame_id.
   */
  virtual void fuse_pose(
      const mrpt::Clock::time_point& timestamp, const mrpt::poses::CPose3DPDFGaussian& pose,
      const std::string& frame_id) = 0;

  /** Integrates new wheels-based odometry observations into the estimator.
   *  This is a convenience method that internally ends up calling
   *  fuse_pose(), but computing the uncertainty of odometry increments
   *  according to a given motion model.
   */
  virtual void fuse_odometry(
      const mrpt::obs::CObservationOdometry& odom, const std::string& odomName = "odom_wheels") = 0;

  /** Integrates new IMU observations into the estimator */
  virtual void fuse_imu(const mrpt::obs::CObservationIMU& imu) = 0;

  /** Integrates new GNSS observations into the estimator */
  virtual void fuse_gnss(const mrpt::obs::CObservationGPS& gps) = 0;

  /** Integrates new twist estimation, given in the local vehicle frame like
   *  NavState::twist, with `twistCov` in the order [vx vy vz wx wy wz]. */
  virtual void fuse_twist(
      const mrpt::Clock::time_point& timestamp, const mrpt::math::TTwist3D& twist,
      const mrpt::math::CMatrixDouble66& twistCov) = 0;

  /** Computes the estimated vehicle state at a given timestep using the
   * observations in the time window. A std::nullopt is returned if there is
   * no valid observations yet, or if requested a timestamp out of the model
   * validity time window (e.g. too far in the future to be trustful).
   */
  virtual std::optional<NavState> estimated_navstate(
      const mrpt::Clock::time_point& timestamp, const std::string& frame_id) = 0;

  /** (Optional virtual method) Returns the estimated trajectory (sequence of
   * timestamped poses) between two time points, in the given frame_id.
   *  \return std::nullopt if not implemented or not able to compute for the
   *          requested time interval.
   */
  virtual std::optional<mrpt::poses::CPose3DInterpolator> estimated_trajectory(
      [[maybe_unused]] const mrpt::Clock::time_point& start_time,  // NOLINT
      [[maybe_unused]] const mrpt::Clock::time_point& end_time,
      [[maybe_unused]] const std::string&             frame_id)
  {
    return {};  // Default: none
  }

  /** (Optional virtual method) Returns true if the estimator has converged
   *  to a stable state with uncertainty below reasonable thresholds.
   *  \param[out] pose The current estimated pose with covariance (in the "map" frame_id)
   *  \return true if converged, false otherwise or if not implemented.
   */
  virtual bool has_converged_localization(
      [[maybe_unused]] mrpt::poses::CPose3DPDFGaussian& pose_in_map) const
  {
    return false;  // Default: not implemented
  }

  /** (Optional virtual method) Provides the estimator with the geo-reference
   *  (datum + T_enu_to_map) of the map it is localizing against, so that GNSS
   *  observations can be converted into map-frame constraints. Typically called
   *  by the localization front-end once the georeferenced map is loaded.
   *  The default implementation ignores it (estimators without GNSS support).
   */
  virtual void set_geo_reference([[maybe_unused]] const mola::Georeferencing& georef)
  {
    // Default: not implemented (estimator does not use GNSS/geo-referencing).
  }

  /** (Optional virtual method) Returns the geo-reference currently in use by
   *  the estimator, or std::nullopt if none has been set / not supported.
   */
  virtual std::optional<mola::Georeferencing> get_geo_reference() const
  {
    return std::nullopt;  // Default: none
  }

  /** (Optional virtual method) Re-expresses the whole estimator state in a new
   *  reference frame: every stored map-frame pose `p` must become `b + p`.
   *
   *  Intended for a one-off gauge change of the map frame (e.g. leveling it
   *  once gravity is known), NOT for a state update: relative motion, and
   *  hence every velocity expressed in the vehicle's own frame, is unchanged
   *  by construction.
   *
   *  \return true if applied, false if this estimator cannot do it (the
   *          default). A caller that gets false must fall back to reset().
   *
   *  \note Declared last on purpose: appending a virtual only grows the
   *        vtable, whereas inserting one shifts the slot index of every
   *        virtual after it. Keep new optional virtuals here, at the end.
   */
  virtual bool transform_frame([[maybe_unused]] const mrpt::poses::CPose3D& b)  // NOLINT
  {
    return false;  // Default: not implemented.
  }

  /** (Optional virtual method) Like fuse_pose(), for a pose whose covariance
   *  is still being computed elsewhere (e.g. by a worker thread of the front
   *  end), so the caller does not have to wait for it. `cov` becomes ready
   *  later, in the parameterization of mrpt::poses::CPose3DPDFGaussian::cov.
   *
   *  Estimators that process measurements asynchronously should override this
   *  to wait for `cov` off the caller's thread. The default waits for it here
   *  and calls fuse_pose().
   */
  virtual void fuse_pose_deferred(
      const mrpt::Clock::time_point& timestamp, const mrpt::poses::CPose3D& mean,
      const std::shared_future<mrpt::math::CMatrixDouble66>& cov, const std::string& frame_id)
  {
    fuse_pose(timestamp, mrpt::poses::CPose3DPDFGaussian(mean, cov.get()), frame_id);
  }

  /** (Optional virtual method) Forgets the motion state (velocities and
   *  recent poses; estimator-tracked sensor biases may be kept, as with
   *  reset()), e.g. after its prediction proved implausible, but keeps the
   *  reference frames: {map}, each odometry frame, the gravity (ENU) alignment
   *  and the geo-reference datum. The poses fused next continue in the same
   *  frames as before. reset(), instead, starts from scratch: the next poses
   *  may define the frames again, as needed after a re-localization.
   *
   *  The default calls reset(). An estimator whose reset() redefines frames
   *  (e.g. anchors {map} to the next pose, or levels gravity again) must
   *  override it to keep them. Inputs still pending at the call may be
   *  dropped. Callable from any thread, like reset() and the fuse_*() methods.
   */
  virtual void reset_motion() { reset(); }

  /** (Optional virtual method) The direction of gravity as estimated by this
   *  filter (e.g. from IMU preintegration), as an "up" unit vector expressed in
   *  `frame_id`: its reference frame, or one of its odometry frames, as in
   *  estimated_navstate(). This is the vertical of that frame as the estimator
   *  sees it, so a front end can level its own registrations against it.
   *
   *  Returns std::nullopt if the estimator does not estimate gravity, has no
   *  estimate yet, or does not know `frame_id`. The default returns nothing.
   */
  virtual std::optional<GravityUpEstimate> estimated_gravity_up(
      [[maybe_unused]] const std::string& frame_id) const
  {
    return std::nullopt;  // Default: not implemented.
  }

 private:
  /// A list of one or multiple MOLA **module names** to which to subscribe
  std::set<std::string> navstate_source_names_;
};

/// Can be used to detect the existence of set_geo_reference() / get_geo_reference() methods in a
/// NavStateFilter implementation.
#define MOLA_KERNEL_NAVSTATE_FILTER_HAS_GEO_REFERENCE

/// Can be used to detect the existence of the transform_frame() method, which
/// re-expresses the estimator state in a new reference frame.
#define MOLA_KERNEL_NAVSTATE_FILTER_HAS_TRANSFORM_FRAME

/// Can be used to detect the existence of the fuse_pose_deferred() method, for
/// a pose whose covariance becomes ready later.
#define MOLA_KERNEL_NAVSTATE_FILTER_HAS_FUSE_POSE_DEFERRED

/// Can be used to detect the existence of the reset_motion() method, a reset
/// that keeps the reference frames (see its docs).
#define MOLA_KERNEL_NAVSTATE_FILTER_HAS_RESET_MOTION

/// Can be used to detect the existence of the estimated_gravity_up() method and
/// the mola::GravityUpEstimate struct.
#define MOLA_KERNEL_NAVSTATE_FILTER_HAS_GRAVITY_UP

}  // namespace mola
