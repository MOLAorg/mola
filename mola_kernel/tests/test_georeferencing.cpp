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
 * @file   test_georeferencing.cpp
 * @brief  Unit tests for the georeferencing helpers
 * @author Jose Luis Blanco Claraco
 * @date   Dec 13, 2026
 */

#include <mola_kernel/Georeferencing.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/topography/conversions.h>

#include <cmath>
#include <iostream>

namespace
{
using mrpt::topography::TGeodeticCoords;

// ENU coordinates (wrt datum) of the point with UTM coordinates (x, y):
mrpt::math::TPoint3D enu_of_utm(
    const TGeodeticCoords& datum, double x, double y, int zone, char hemisphere)
{
  TGeodeticCoords geo;
  mrpt::topography::UTMToGeodetic(
      mrpt::topography::TUTMCoords(x, y, datum.height), zone, hemisphere, geo);
  mrpt::math::TPoint3D enu;
  mrpt::topography::geodeticToENU_WGS84(geo, enu, datum);
  return enu;
}

void check_place(
    const TGeodeticCoords& datum, int expectedZone, double expectedConvergenceDeg,
    double toleranceDeg)
{
  int        zone = 0;
  char       band = 0;
  const auto T    = mola::T_enu_to_utm(datum, zone, band);

  ASSERT_EQUAL_(zone, expectedZone);
  const double yawDeg = mrpt::RAD2DEG(T.yaw());
  if (std::abs(yawDeg - expectedConvergenceDeg) > toleranceDeg)
  {
    THROW_EXCEPTION_FMT(
        "Grid convergence at lat=%f lon=%f: %f deg, expected %f deg", datum.lat.decimal_value,
        datum.lon.decimal_value, yawDeg, expectedConvergenceDeg);
  }

  // UTM points up to 1 km away must land on their true ENU coordinates, up to the
  // UTM scale factor (|k-1| < 1e-3, so < 1 m here):
  mrpt::topography::TUTMCoords utm;
  int                          z = 0;
  char                         b = 0;
  mrpt::topography::GeodeticToUTM(datum, utm, z, b);
  const char hemisphere = datum.lat.decimal_value >= 0 ? 'N' : 'S';
  for (const auto& [dx, dy] : {std::pair{1000.0, 0.0}, {0.0, 1000.0}, {-700.0, -700.0}})
  {
    const auto expected = enu_of_utm(datum, utm.x + dx, utm.y + dy, zone, hemisphere);
    const auto actual = T.composePoint(mrpt::math::TPoint3D(utm.x + dx, utm.y + dy, datum.height));
    const double err  = std::hypot(actual.x - expected.x, actual.y - expected.y);
    if (err > 1.0)
    {
      THROW_EXCEPTION_FMT(
          "UTM point (%+.0f, %+.0f) m away from the datum: %.3f m off its ENU position", dx, dy,
          err);
    }
  }
  // The datum itself (z: its height) is the ENU origin:
  const auto o = T.composePoint(mrpt::math::TPoint3D(utm.x, utm.y, datum.height));
  ASSERT_LT_(o.norm(), 1e-6);
}

void test_grid_convergence()
{
  // Expected values from PROJ (meridian convergence, with the opposite sign).
  // On the central meridian of zone 30 (-3 deg), grid and true north agree:
  check_place(TGeodeticCoords(37.6, -3.0, 800.0), 30, 0.0, 1e-4);
  // East of it, in the northern hemisphere, grid north is east of true north
  // (approx. delta_lon * sin(lat) = 0.934 * sin(37.64) = 0.57 deg):
  check_place(TGeodeticCoords(37.642359769, -2.066569888, 843.0), 30, -0.5701, 2e-3);
  // West of the central meridian of zone 31 (3 deg), the opposite:
  check_place(TGeodeticCoords(48.85, 2.35, 50.0), 31, 0.4894, 2e-3);
  // Southern hemisphere, west of the central meridian of zone 56 (153 deg):
  check_place(TGeodeticCoords(-33.86, 151.21, 30.0), 56, -0.9976, 2e-3);
}

}  // namespace

int main()
{
  try
  {
    test_grid_convergence();
    std::cout << "All georeferencing tests passed.\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << "Test failed: " << e.what() << "\n";
    return 1;
  }
}
