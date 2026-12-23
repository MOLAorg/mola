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
 * @file   Georeferencing.cpp
 * @brief  Georeferencing helpers
 * @author Jose Luis Blanco Claraco
 * @date   Dec 13, 2026
 */

#include <mola_kernel/Georeferencing.h>
#include <mrpt/topography/conversions.h>

#include <cmath>

namespace mola
{
mrpt::poses::CPose3D T_enu_to_utm(
    const mrpt::topography::TGeodeticCoords& datum, int& utmZone, char& utmBand)
{
  using namespace mrpt::topography;

  TUTMCoords utmOfDatum;
  GeodeticToUTM(datum, utmOfDatum, utmZone, utmBand);

  // ENU coordinates of the UTM grid point (dx, dy) away from the datum, in its zone:
  const char hemisphere     = datum.lat.decimal_value >= 0 ? 'N' : 'S';
  const auto enuOfGridPoint = [&](double dx, double dy)
  {
    TGeodeticCoords geo;
    UTMToGeodetic(
        TUTMCoords(utmOfDatum.x + dx, utmOfDatum.y + dy, datum.height), utmZone, hemisphere, geo);
    mrpt::math::TPoint3D enu;
    geodeticToENU_WGS84(geo, enu, datum);
    return enu;
  };

  // Grid convergence: the angle from true north (ENU +Y) to grid north (UTM +Y),
  // from the ENU direction of a short segment along grid north:
  constexpr double HALF_LENGTH = 100.0;  // [m]
  const auto       south       = enuOfGridPoint(0, -HALF_LENGTH);
  const auto       north       = enuOfGridPoint(0, HALF_LENGTH);
  const double     yaw         = std::atan2(north.y - south.y, north.x - south.x) - M_PI / 2;

  // A UTM point p (z: height) has ENU coordinates R(yaw) * (p - utmOfDatum):
  return mrpt::poses::CPose3D::FromYawPitchRoll(yaw, 0, 0) +
         mrpt::poses::CPose3D::FromTranslation(-utmOfDatum.x, -utmOfDatum.y, -utmOfDatum.z);
}

mrpt::poses::CPose3DPDFGaussian pose_in_enu(
    const Georeferencing& g, const mrpt::poses::CPose3D& poseInMap,
    const std::optional<mrpt::math::CMatrixDouble66>& covInMap)
{
  mrpt::poses::CPose3DPDFGaussian inMap;
  inMap.mean = poseInMap;
  if (covInMap)
  {
    inMap.cov = *covInMap;
  }
  mrpt::poses::CPose3DPDFGaussian inEnu = g.T_enu_to_map;
  inEnu += inMap;
  return inEnu;
}

}  // namespace mola
