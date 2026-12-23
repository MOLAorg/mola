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
 * @file   LocalizationSourceBase.h
 * @brief  Virtual interface for SLAM/odometry methods publishing poses
 * @author Jose Luis Blanco Claraco
 * @date   Mar 13, 2024
 */
#pragma once

#include <mrpt/core/Clock.h>
#include <mrpt/core/lock_helper.h>
#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/math/TPose3D.h>

#include <functional>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

/** Feature macro: LocalizationUpdate has `enu_position_cov`. For sources built
 *  against several mola_kernel versions (e.g. mola_state_estimation). */
#define MOLA_KERNEL_LOCALIZATION_UPDATE_HAS_ENU_POSITION_COV 1

namespace mola
{
/** Virtual interface for SLAM/odometry methods publishing poses.
 *
 * Publishers must call advertiseUpdatedLocalization(), subscribers
 * must call subscribeToLocalizationUpdates() providing a callback that returns
 * as fast as possible.
 *
 * \ingroup mola_kernel_interfaces_grp */
class LocalizationSourceBase
{
 public:
  LocalizationSourceBase() = default;

  struct LocalizationUpdate
  {
    LocalizationUpdate() = default;

    /** The timestamp associated to the new KeyFrame localization. */
    mrpt::Clock::time_point timestamp;

    /** Vehicle/robot pose is given wrt this frame of reference */
    std::string reference_frame = "map";

    /** Vehicle/robot pose frame */
    std::string child_frame = "base_link";

    /** The source of the localization (e.g. "slam", "lidar_odometry",
     * "wheel_odometry", etc.) */
    std::string method = "slam";

    mrpt::math::TPose3D                        pose;
    std::optional<mrpt::math::CMatrixDouble66> cov;

    /** Localization "quality": 0.0=worst, 1.0=best
     *  \note Field added in MOLA v1.4.0 */
    double quality = 1.0;

    /** Covariance [m^2] of the position of `child_frame` (as in `pose`) in the
     *  ENU frame of the geo-reference (E, N, U axes), if the source estimates it
     *  jointly with T_enu_to_map. Composing the covariances of T_enu_to_map and
     *  of `pose` ignores their correlation: for a jointly estimated
     *  geo-reference, that usually overestimates it, more so far from the `map`
     *  origin. It may be that of a slightly older state than `pose` (e.g. the
     *  latest keyframe).
     *  \note Field added in MOLA v3.9.0 */
    std::optional<mrpt::math::CMatrixDouble33> enu_position_cov;
  };

  using localization_updates_callback_t = std::function<void(const LocalizationUpdate&)>;

  void subscribeToLocalizationUpdates(const localization_updates_callback_t& callback)
  {
    auto lck = mrpt::lockHelper(locUpdSubsMtx_);
    locUpdSubs_.push_back(callback);
  }

 protected:
  bool anyUpdateLocalizationSubscriber()
  {
    auto lck = mrpt::lockHelper(locUpdSubsMtx_);
    return !locUpdSubs_.empty();
  }

  void advertiseUpdatedLocalization(const LocalizationUpdate& l)
  {
    auto lck = mrpt::lockHelper(locUpdSubsMtx_);
    for (const auto& callback : locUpdSubs_)
    {
      try
      {
        callback(l);
      }
      catch (const std::exception& e)
      {
        std::cerr << "[LocalizationSourceBase] Exception in callback: " << e.what();
      }
    }
  }

 private:
  std::vector<localization_updates_callback_t> locUpdSubs_;
  std::mutex                                   locUpdSubsMtx_;
};

}  // namespace mola
