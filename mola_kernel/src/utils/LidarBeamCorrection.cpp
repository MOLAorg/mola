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
 * @file   LidarBeamCorrection.cpp
 * @brief  Per-sensor correction of the elevation angle of LiDAR beams
 * @author Jose Luis Blanco Claraco
 * @date   Dec 6, 2026
 */

#include <mola_kernel/utils/LidarBeamCorrection.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/core/format.h>
#include <mrpt/obs/CObservationPointCloud.h>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

using namespace mola;

namespace
{
/** Points closer than this to their beam origin are left as they are [m]. */
constexpr double MIN_RANGE = 0.01;

const char* const RING_FIELD = mrpt::maps::CPointsMap::POINT_FIELD_RING_ID;

std::string number(double v) { return mrpt::format("%.10g", v); }

double finiteNumber(const mrpt::containers::yaml& n, const std::string& what)
{
  const double v = n.as<double>();
  ASSERTMSG_(std::isfinite(v), what + " must be a finite number");
  return v;
}

/** An elevation offset [deg]: larger ones can only be a mistake, and would
 * take beams past the vertical. */
double elevationOffset(const mrpt::containers::yaml& n, const std::string& what)
{
  const double deg = finiteNumber(n, what);
  ASSERTMSG_(std::abs(deg) < 90.0, what + " must be within (-90, 90) degrees");
  return deg;
}
}  // namespace

void LidarBeamCorrection::loadFromYaml(const mrpt::containers::yaml& c, const std::string& source)
{
  ASSERTMSG_(c.isMap(), "A LiDAR beam correction must be a map with one entry per sensor");

  const std::lock_guard<std::mutex> lck(mtx_);

  for (const auto& [key, value] : c.asMap())
  {
    const auto                   name = key.as<std::string>();
    const mrpt::containers::yaml entry(value);

    ASSERTMSG_(
        entry.isMap() && entry.has("d_elevation_deg"),
        "LiDAR beam correction of '" + name + "': missing 'd_elevation_deg'");
    ASSERTMSG_(
        sensors_.count(name) == 0,
        "LiDAR beam correction of '" + name + "': the sensor is defined twice");

    // Fail on what is not understood, instead of applying half a correction:
    for (const auto& [k, v] : entry.asMap())
    {
      const auto param = k.as<std::string>();
      ASSERTMSG_(
          param == "d_elevation_deg" || param == "beam_origin_m",
          "LiDAR beam correction of '" + name + "': unsupported parameter '" + param + "'");
    }

    Sensor s;
    s.summary = "d_elevation_deg=";

    const auto dElevation = entry["d_elevation_deg"];
    if (dElevation.isMap())
    {
      auto& table = s.correction.d_elevation_per_ring;
      for (const auto& [k, v] : dElevation.asMap())
      {
        const int    ring = k.as<int>();
        const double deg  = elevationOffset(mrpt::containers::yaml(v), "d_elevation_deg of a ring");
        ASSERTMSG_(ring >= 0, mrpt::format("Invalid ring index %i", ring));
        if (table.size() <= static_cast<std::size_t>(ring))
        {
          table.resize(
              static_cast<std::size_t>(ring) + 1, std::numeric_limits<double>::quiet_NaN());
        }
        table[static_cast<std::size_t>(ring)] = mrpt::DEG2RAD(deg);
      }
      ASSERTMSG_(!table.empty(), "LiDAR beam correction of '" + name + "': empty per-ring table");

      std::string rows;
      for (std::size_t ring = 0; ring < table.size(); ring++)
      {
        if (!std::isnan(table[ring]))
        {
          rows += (rows.empty() ? "" : ", ") + std::to_string(ring) + ": " +
                  number(mrpt::RAD2DEG(table[ring]));
        }
      }
      s.summary += "{" + rows + "}";
    }
    else
    {
      const double deg         = elevationOffset(dElevation, "d_elevation_deg");
      s.correction.d_elevation = mrpt::DEG2RAD(deg);
      s.summary += number(deg);
    }

    if (entry.has("beam_origin_m"))
    {
      s.correction.beam_origin_m = finiteNumber(entry["beam_origin_m"], "beam_origin_m");
    }
    s.summary += " beam_origin_m=" + number(s.correction.beam_origin_m);
    s.summary += " (source: " + source + ")";

    sensors_.emplace(name, std::move(s));
  }
}

std::optional<std::string> LidarBeamCorrection::apply(
    const mrpt::obs::CObservation::Ptr& obs, const std::string& streamName)
{
  ASSERT_(obs);

  // The whole call is serialized: a second thread must not be told that a
  // cloud is already corrected while the first one is still writing to it.
  const std::lock_guard<std::mutex> lck(mtx_);

  if (sensors_.empty())
  {
    return {};
  }
  auto it = streamName.empty() ? sensors_.end() : sensors_.find(streamName);
  if (it == sensors_.end())
  {
    it = sensors_.find(obs->sensorLabel);
  }
  if (it == sensors_.end())
  {
    return {};
  }
  Sensor& sensor = it->second;

  const auto obsCloud = std::dynamic_pointer_cast<mrpt::obs::CObservationPointCloud>(obs);
  ASSERTMSG_(
      obsCloud, mrpt::format(
                    "A LiDAR beam correction is defined for '%s', but its observations are of "
                    "type '%s': only mrpt::obs::CObservationPointCloud is supported",
                    it->first.c_str(), obs->GetRuntimeClass()->className));

  obsCloud->load();  // for clouds stored in external files
  if (!obsCloud->pointcloud)
  {
    return {};
  }

  // At most once per cloud object:
  if (corrected_.count(obsCloud->pointcloud) != 0)
  {
    return {};
  }
  correctPointCloud(*obsCloud->pointcloud, sensor.correction);
  corrected_.insert(obsCloud->pointcloud);

  // Expired entries are dropped from time to time, so the set only grows with
  // the number of clouds kept alive.
  if (corrected_.size() >= corrected_purge_size_)
  {
    for (auto itCloud = corrected_.begin(); itCloud != corrected_.end();)
    {
      itCloud = itCloud->expired() ? corrected_.erase(itCloud) : std::next(itCloud);
    }
    corrected_purge_size_ = std::max<std::size_t>(64, 2 * corrected_.size());
  }

  if (sensor.reported)
  {
    return {};
  }
  sensor.reported = true;
  return "lidar_beam_correction: sensor='" + it->first + "' sensorLabel='" + obs->sensorLabel +
         "' " + sensor.summary;
}

std::size_t LidarBeamCorrection::correctPointCloud(
    mrpt::maps::CPointsMap& pc, const SensorCorrection& c)
{
  const std::size_t N = pc.size();
  if (N == 0)
  {
    return 0;
  }

  auto* xs = pc.getPointsBufferRef_float_field("x");
  auto* ys = pc.getPointsBufferRef_float_field("y");
  auto* zs = pc.getPointsBufferRef_float_field("z");
  ASSERT_(xs && ys && zs);
  ASSERT_(xs->size() == N && ys->size() == N && zs->size() == N);

  // The ring of each point is only needed for a per-ring table:
  const auto&       table    = c.d_elevation_per_ring;
  const bool        perRing  = !table.empty();
  const auto* const ringsU16 = perRing ? pc.getPointsBufferRef_uint16_field(RING_FIELD) : nullptr;
  const auto* const ringsU8  = perRing ? pc.getPointsBufferRef_uint8_field(RING_FIELD) : nullptr;
  const auto* const ringsF   = perRing ? pc.getPointsBufferRef_float_field(RING_FIELD) : nullptr;
  const bool        useU16   = ringsU16 && ringsU16->size() == N;
  const bool        useU8    = !useU16 && ringsU8 && ringsU8->size() == N;
  const bool        useF     = !useU16 && !useU8 && ringsF && ringsF->size() == N;
  ASSERTMSG_(
      !perRing || useU16 || useU8 || useF,
      mrpt::format(
          "A per-ring LiDAR beam correction needs a per-point '%s' field (uint8, uint16 or float)",
          RING_FIELD));

  // Returns a ring beyond the table for values that are not a ring of it.
  const auto ringOf = [&](std::size_t i) -> std::size_t
  {
    if (useU16)
    {
      return (*ringsU16)[i];
    }
    if (useU8)
    {
      return (*ringsU8)[i];
    }
    // Negative, non-finite and too large values have no row:
    const float r = (*ringsF)[i];
    if (!(r >= 0.0F) || r >= static_cast<float>(table.size()))
    {
      return table.size();
    }
    return static_cast<std::size_t>(std::round(r));
  };

  const double b       = c.beam_origin_m;
  std::size_t  changed = 0;

  for (std::size_t i = 0; i < N; i++)
  {
    double dElevation = c.d_elevation;
    if (perRing)
    {
      const std::size_t ring = ringOf(i);
      if (ring >= table.size() || std::isnan(table[ring]))
      {
        continue;  // a ring without a row
      }
      dElevation = table[ring];
    }

    const double x = (*xs)[i];
    const double y = (*ys)[i];
    const double z = (*zs)[i];

    // Null points mark invalid returns and must stay null.
    if (x == 0 && y == 0 && z == 0)
    {
      continue;
    }

    // Beam origin, at the encoder angle of the point: horizontally,
    // p = b u(theta) + range_h u(theta), a fixed point that contracts by
    // b / range_h.
    double ox = 0;
    double oy = 0;
    if (b != 0)
    {
      double az = std::atan2(y, x);
      for (int iter = 0; iter < 4; iter++)
      {
        az = std::atan2(y - b * std::sin(az), x - b * std::cos(az));
      }
      ox = b * std::cos(az);
      oy = b * std::sin(az);
    }
    const double qx  = x - ox;
    const double qy  = y - oy;
    const double qh  = std::hypot(qx, qy);
    const double rho = std::hypot(qh, z);
    if (!std::isfinite(rho) || rho < MIN_RANGE)
    {
      continue;
    }
    const double e  = std::atan2(z, qh) + dElevation;
    const double a  = std::atan2(qy, qx);
    const double ce = std::cos(e);

    (*xs)[i] = static_cast<float>(ox + rho * ce * std::cos(a));
    (*ys)[i] = static_cast<float>(oy + rho * ce * std::sin(a));
    (*zs)[i] = static_cast<float>(rho * std::sin(e));
    changed++;
  }

  if (changed != 0)
  {
    pc.mark_as_modified();
  }
  return changed;
}
