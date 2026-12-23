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
 * @file   Georeferencing.h
 * @brief  Defines a common georeferencing data structure, similar to mp2p_icp
 * but independent
 * @author Jose Luis Blanco Claraco
 * @date   Jan 31, 2025
 */
#pragma once

#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>
#include <mrpt/topography/data_types.h>

#include <optional>

namespace mola
{
/** Defines a common georeferencing data structure, similar to mp2p_icp but
 * independent of that library.
 *
 * \ingroup mola_kernel_grp */
struct Georeferencing
{
  Georeferencing() = default;

  /** The geodetic coordinates (on WGS-84) of the metric map ENU frame of
   * reference. */
  mrpt::topography::TGeodeticCoords geo_coord;

  /** The SE(3) transformation from the ENU (earth-north-up) frame
   * to the metric map local frame of reference.
   * If this is the identity (default) it means the map is already in
   * ENU coordinates (i.e. +X is East, +Y is North, +Z is up) and
   * the point (0,0,0) is the one having the geodetic coordinates
   * geo_coord
   */
  mrpt::poses::CPose3DPDFGaussian T_enu_to_map;
};

/** Returns the pose of the UTM frame (the grid of the UTM zone of \a datum) with
 * respect to the ENU frame at \a datum, so a point with UTM coordinates `p` (and
 * its height as `z`) has ENU coordinates `T_enu_to_utm + p`.
 *
 * Both frames share the vertical axis, but not the horizontal ones: UTM grid north
 * and true north differ by the grid convergence angle, up to a few degrees, which
 * is the yaw of the returned pose. Grid distances also differ from true ones by
 * the scale factor of the projection (|k-1| < 1e-3), which a rigid transformation
 * cannot represent.
 *
 * \param[out] utmZone The UTM zone of \a datum.
 * \param[out] utmBand The UTM latitude band of \a datum.
 */
mrpt::poses::CPose3D T_enu_to_utm(
    const mrpt::topography::TGeodeticCoords& datum, int& utmZone, char& utmBand);

/** Returns the pose of a vehicle in the ENU frame of \a g, from its pose in the
 * map frame and that pose covariance, if any (MRPT `[x y z yaw pitch roll]`
 * parameterization). The covariance composes that of `T_enu_to_map` and the given
 * one, as if they were independent: for a geo-reference estimated jointly with the
 * vehicle poses, that usually overestimates it, more so far from the map origin.
 */
mrpt::poses::CPose3DPDFGaussian pose_in_enu(
    const Georeferencing& g, const mrpt::poses::CPose3D& poseInMap,
    const std::optional<mrpt::math::CMatrixDouble66>& covInMap);

}  // namespace mola
