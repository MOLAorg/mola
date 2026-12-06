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
 * @file   LidarBeamCorrection.h
 * @brief  Per-sensor correction of the elevation angle of LiDAR beams
 * @author Jose Luis Blanco Claraco
 * @date   Dec 6, 2026
 */
#pragma once

#include <mrpt/containers/yaml.h>
#include <mrpt/maps/CPointsMap.h>
#include <mrpt/obs/CObservation.h>

#include <cstddef>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace mola
{
/** Corrects the elevation angle of the beams of spinning LiDARs, in place, in
 *  the point clouds of selected sensors.
 *
 * Each point \f$ p \f$, in the frame of the sensor, is read as a ray from its
 * beam origin \f$ o \f$ with range \f$ \rho \f$, elevation \f$ e \f$ and
 * azimuth \f$ a \f$, and replaced by
 *
 * \f[ p' = o + \rho \, (\cos(e + \delta) \cos a, \cos(e + \delta) \sin a,
 *          \sin(e + \delta)) \f]
 *
 * where \f$ \delta \f$ (`d_elevation_deg`) is what must be added to the
 * reported elevation (true minus reported). The range does not change, and
 * neither does the azimuth as long as the corrected elevation stays within
 * +-90 degrees. The beam origin is the sensor origin, unless `beam_origin_m` gives the
 * radius \f$ b \f$ of a circle of beam origins,
 * \f$ o = b (\cos\theta, \sin\theta, 0) \f$ at the encoder angle
 * \f$ \theta \f$ of the point. All operations are done in double precision and
 * the result is rounded to the `float` coordinates of the cloud.
 *
 * Points that are never modified: those with a coordinate that is not finite,
 * null points (0,0,0), the usual mark of an invalid return, points closer than
 * 1 cm to their beam origin, and points of rings without a row in a per-ring
 * table. No other point field is modified.
 *
 * Corrections are given in YAML as a map with one entry per sensor, whose key
 * is the sensor label of the observations or the name of their source stream
 * (e.g. a ROS topic):
 *
 * \code{.yaml}
 * /lidar/points:
 *   d_elevation_deg: 0.1    # one value for all points [deg], or
 *   # d_elevation_deg: {0: 0.05, 1: -0.03, 5: 0.02}   # a table per ring
 *   # beam_origin_m: 0.015  # optional
 * \endcode
 *
 * `d_elevation_deg` values must be within (-90, 90) degrees. A per-ring table
 * needs a per-point `ring` field (uint8, uint16 or float); float values are
 * rounded to the nearest ring, and negative or non-finite ones have no row.
 *
 * The correction is meant to be applied once, where the cloud is created:
 * mola::RawDataSourceBase does it for data sources, and never for filters
 * (mola::FilterBase), whose input was already corrected by its source.
 *
 * This class is thread safe.
 *
 * \ingroup mola_kernel_grp */
class LidarBeamCorrection
{
 public:
  /** The correction of one sensor, in SI units. */
  struct SensorCorrection
  {
    /** Added to the elevation of all points [rad], if there is no table. */
    double d_elevation = 0;

    /** If not empty, used instead of `d_elevation`: what to add to the
     * elevation of the points of each ring [rad], indexed by ring. NaN marks
     * a ring without a row. */
    std::vector<double> d_elevation_per_ring;

    /** Radius of the circle of beam origins [m]; 0: a single origin. */
    double beam_origin_m = 0;
  };

  /** Adds the corrections defined in `c`, a map with the format described
   * above.
   * \param source Where `c` comes from; it is only used in the summaries
   * returned by apply().
   * \exception std::exception On malformed contents, unknown keys, values out
   * of range, or a sensor defined twice. */
  void loadFromYaml(const mrpt::containers::yaml& c, const std::string& source);

  /** True if no correction is defined: apply() does nothing. */
  [[nodiscard]] bool empty() const
  {
    const std::lock_guard<std::mutex> lck(mtx_);
    return sensors_.empty();
  }

  /** Corrects the point cloud of `obs`, in place, if there is a correction
   * for `streamName` (if not empty) or, otherwise, for its `sensorLabel`.
   *
   * Each point cloud object is corrected at most once, no matter how many
   * times it goes through this method, so it is safe to call it from every
   * path that delivers the same (shared) observation.
   *
   * \return Only for the first cloud corrected for each sensor: a one-line
   * summary of the correction in use and its source, to be logged.
   * \exception std::exception If the observation is not a point cloud, or a
   * per-ring table is defined and the cloud has no `ring` field. */
  std::optional<std::string> apply(
      const mrpt::obs::CObservation::Ptr& obs, const std::string& streamName = {});

  /** Corrects all the points of `pc`, given in the frame of the sensor, in
   * place and unconditionally.
   * \return The number of modified points. */
  static std::size_t correctPointCloud(mrpt::maps::CPointsMap& pc, const SensorCorrection& c);

 private:
  struct Sensor
  {
    SensorCorrection correction;
    std::string      summary;  //!< parameter values and source, for logging
    bool             reported = false;
  };

  using weak_cloud_t = std::weak_ptr<mrpt::maps::CPointsMap>;

  std::map<std::string, Sensor> sensors_;  //!< by sensor label or stream name
  mutable std::mutex            mtx_;

  /** Clouds already corrected and still alive somewhere. */
  std::set<weak_cloud_t, std::owner_less<weak_cloud_t>> corrected_;
  std::size_t                                           corrected_purge_size_ = 64;
};

}  // namespace mola
