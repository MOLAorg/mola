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
 * @file   SharedKeyframeMap.h
 * @brief  Virtual interface for a central-map keyframe-insertion sink.
 * @author Jose Luis Blanco Claraco
 * @date   2026
 */
#pragma once

#include <mrpt/containers/yaml.h>
#include <mrpt/core/Clock.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

/** Feature macro: when defined, SharedKeyframeMap offers the optional
 *  keyframe_map_snapshot(): read access to the keyframes of the central map
 *  and their current pose estimates. */
#define MOLA_KERNEL_SHARED_KEYFRAME_MAP_HAS_SNAPSHOT 1

/** Feature macro: when defined, SharedKeyframeMap offers the optional
 *  set_keyframe_metadata() (default: not supported). */
#define MOLA_KERNEL_SHARED_KEYFRAME_MAP_HAS_METADATA 1

namespace mola
{
/** Mixin interface for a central-map backend (e.g. `mola_mapper_3d`) that
 *  accepts keyframe-insertion requests from front ends (LIO/VIO), decoupled
 *  from the front end's own internal local map / odometry frame.
 *
 *  A front end detects this sink the same way it detects a `NavStateFilter`
 *  (`ExecutableBase::findService<SharedKeyframeMap>()`) and, when present,
 *  pushes keyframes using its own existing keyframing/sparsity criteria, in
 *  addition to (or instead of) writing its own `.simplemap`.
 *
 *  Implementations are required to be thread-safe.
 *
 *  Optionally, a central map also gives read access to its keyframes and their
 *  current pose estimates (keyframe_map_snapshot()), e.g. for a module that
 *  annotates the map as it grows and as its poses are corrected.
 *
 *  \ingroup mola_kernel_interfaces_grp
 */
class SharedKeyframeMap
{
 public:
  using KeyFrameID = uint64_t;

  SharedKeyframeMap()                                    = default;
  SharedKeyframeMap(const SharedKeyframeMap&)            = default;
  SharedKeyframeMap& operator=(const SharedKeyframeMap&) = default;
  SharedKeyframeMap(SharedKeyframeMap&&)                 = default;
  SharedKeyframeMap& operator=(SharedKeyframeMap&&)      = default;
  virtual ~SharedKeyframeMap();

  /** A request from a front end to insert one keyframe into the central map. */
  struct KeyframeInsertRequest
  {
    KeyframeInsertRequest() = default;

    /** Time of the keyframe. */
    mrpt::Clock::time_point timestamp;

    /** Identifies the requesting odometry source (e.g. "odom_lidar"). One
     *  `{odom_i}` frame is created per distinct `source_frame_id`. Use a
     *  DEDICATED name here, distinct from any `frame_id` the same front end
     *  also uses for dense, every-sample `NavStateFilter::fuse_pose()` calls
     *  (e.g. for short-term prediction): mixing the two on the same frame lets
     *  this sink's anchor-once tie collide with the dense path's already-
     *  present tie on the same (possibly relocalization-seeded) keyframe,
     *  which has been observed to ill-condition the graph in practice. */
    std::string source_frame_id;

    /** Pose of the keyframe (vehicle/base_link) with respect to
     *  `{source_frame_id}`, i.e. the front end's own odometry estimate at
     *  `timestamp`. The receiving backend is expected to chain consecutive
     *  requests from the same source via their *relative* motion (tight,
     *  reflecting the front end's local accuracy), using the absolute value
     *  only to anchor the first keyframe of each source: this lets the
     *  backend's own global corrections (gravity, GNSS, loop closure)
     *  override the front end's accumulated absolute drift. The covariance
     *  is informational only: a conforming backend uses its own configured
     *  noise for these factors, not this covariance (real front ends can
     *  report pathologically tiny values, e.g. a relocalization seed). */
    mrpt::poses::CPose3DPDFGaussian pose_in_source;

    /** Raw observations / annotations for this keyframe (point clouds,
     *  images, IMU windows, etc.), merged into the central map's keyframe
     *  storage. The observation objects are shared from then on by the front
     *  end, the map and the readers of keyframe_map_snapshot(): none of them
     *  modifies them afterwards. */
    mrpt::obs::CSensoryFrame observations;

    /** Front-end-reported quality in [0,1] (0=worst, 1=best). May be used to
     *  scale the noise of the relative-pose factor chaining this keyframe to
     *  the previous one from the same source. */
    double quality = 1.0;
  };

  /** Requests inserting one keyframe into the central map.
   *  \return The central-map keyframe id, or `std::nullopt` if the request
   *  was rejected. Ids are 0, 1, 2... in insertion order, and are never
   *  removed nor renumbered.
   */
  virtual std::optional<KeyFrameID> requestInsertKeyframe(const KeyframeInsertRequest& req) = 0;

  /** @name Optional read access and keyframe metadata (default implementations:
   *  not available)
   * @{ */

  /** The keyframes of the central map with their current pose estimates. */
  struct KeyframeMapSnapshot
  {
    KeyframeMapSnapshot() = default;

    /** Changes whenever the pose estimates of keyframes already in the map
     *  change (e.g. after each solve of a global pose graph). */
    std::uint64_t poses_revision = 0;

    /** Current pose estimate (vehicle frame) in the map frame of every
     *  keyframe, by id (0, 1, ...). */
    std::vector<mrpt::poses::CPose3D> poses;

    /** Time of every keyframe, by id. */
    std::vector<mrpt::Clock::time_point> timestamps;

    /** Id of the first keyframe in `observations`. */
    KeyFrameID first_id = 0;

    /** Observations of the keyframes `first_id`, `first_id + 1`, ..., as
     *  inserted (KeyframeInsertRequest::observations). Shallow copies: the
     *  observation objects are shared with the map and other modules and are
     *  read-only for everyone. To load, unload or modify one, work on a deep
     *  copy (e.g. a CObservationImage copy shares its pixels: copy the image
     *  too). */
    std::vector<mrpt::obs::CSensoryFrame> observations;

    /** True once the map will not change any more (e.g. after the end-of-run
     *  passes of a mapper): no new keyframes and no new pose estimates. The
     *  map saves its keyframes after this, once the writers of keyframe
     *  metadata have sent their last values (see set_keyframe_metadata()). */
    bool is_final = false;

    /** File the map is (or will be) saved to, if any, so annotations can be
     *  saved next to it. Empty: none. */
    std::string map_file;
  };

  /** A snapshot of the map: the poses of all keyframes, and the observations
   *  of those from `firstId` on (none if there are no such keyframes).
   *  Thread-safe; providers hold their locks only to copy, so it can be
   *  called periodically from any thread, also before the map module is
   *  initialized. Nothing if the map does not offer read access (the
   *  default) or is not ready yet. */
  [[nodiscard]] virtual std::optional<KeyframeMapSnapshot> keyframe_map_snapshot(
      [[maybe_unused]] KeyFrameID firstId) const
  {
    return std::nullopt;
  }

  /** Sets the top-level `key` of the metadata of some keyframes, by id: the
   *  per-keyframe YAML map stored in the simple-map (see "MOLA keyframe
   *  metadata" in the docs). When the map saves its keyframes, it writes the
   *  values current at that time into each keyframe's metadata comment, next
   *  to what is there already; a key the comment already has (written by the
   *  keyframe's front end) is kept as it is. Later values replace earlier
   *  ones, and a null value withdraws the one this API set for that keyframe.
   *
   *  The end of the run:
   *  - A writer registers its key early, with a call with no values and
   *    `lastValues = false`, as soon as it finds the map (before the map
   *    becomes final).
   *  - `lastValues = true` means "this writer sends nothing more for this
   *    key". A writer sends it once its values are final (normally after it
   *    has seen KeyframeMapSnapshot::is_final, or at once if they do not
   *    depend on the final poses), and also whenever it stops for any other
   *    reason (an error, shutdown).
   *  - Before saving, the map waits until every registered key got its last
   *    values, up to a timeout that every write extends. It waits only for
   *    keys registered before it starts saving, and refuses every call from
   *    then on: a writer that registers late loses its values.
   *
   *  Thread-safe. \return false, and nothing is stored, if the map does not
   *  keep keyframe metadata (the default), is not ready yet, the key is not
   *  valid (empty, not made of letters, digits and '_', or reserved, e.g.
   *  `version`), an id is not a keyframe of the map, or the map was already
   *  saved. */
  virtual bool set_keyframe_metadata(
      [[maybe_unused]] const std::string&                                  key,
      [[maybe_unused]] const std::map<KeyFrameID, mrpt::containers::yaml>& values,
      [[maybe_unused]] bool                                                lastValues)
  {
    return false;
  }

  /** @} */
};

}  // namespace mola
