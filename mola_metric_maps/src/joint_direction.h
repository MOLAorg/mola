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
 * @file   joint_direction.h
 * @brief  The direction of a cov-to-cov pair, from the neighbors of both points
 * @author Jose Luis Blanco Claraco
 * @date   Dec 28, 2026
 */
#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>

namespace mola::internal
{
/** Unit normal of a disc: a covariance with `lambda` in (0,1) along the normal,
 *  and 1 in the plane, as shapePointCovariance() makes them. */
inline Eigen::Vector3f discNormal(const Eigen::Matrix3f& disc)
{
  // I - disc = (1 - lambda) * n * n^T: all its columns are along the normal.
  const Eigen::Matrix3f nnT = Eigen::Matrix3f::Identity() - disc;
  Eigen::Index          k   = 0;
  nnT.diagonal().maxCoeff(&k);
  return nnT.col(k).normalized();
}

/** Unit eigenvector of the smallest eigenvalue of a symmetric positive
 *  semi-definite matrix.
 *
 *  This runs once per pair and ICP iteration, hence no eigen-decomposition: the
 *  adjugate has the same eigenvectors, that one with the largest eigenvalue, so
 *  its powers tend to it. If the two smallest eigenvalues are almost equal, any
 *  direction in their plane is as good, and a mixture of both comes out.
 *
 *  All the matrices are symmetric, so only six elements of each are computed. */
inline Eigen::Vector3d smallestAxis(const Eigen::Matrix3d& m)
{
  // The adjugate of the matrix of a perfect line is zero. Adding a multiple of the
  // identity avoids it, and does not change any eigenvector:
  constexpr double MIN_RATIO = 1e-6;
  const double     extra     = MIN_RATIO * m.trace();
  const double     mxx       = m(0, 0) + extra;
  const double     myy       = m(1, 1) + extra;
  const double     mzz       = m(2, 2) + extra;

  // Its adjugate:
  double xx = myy * mzz - m(1, 2) * m(1, 2);
  double xy = m(0, 2) * m(1, 2) - m(0, 1) * mzz;
  double xz = m(0, 1) * m(1, 2) - m(0, 2) * myy;
  double yy = mxx * mzz - m(0, 2) * m(0, 2);
  double yz = m(0, 1) * m(0, 2) - mxx * m(1, 2);
  double zz = mxx * myy - m(0, 1) * m(0, 1);

  double trace = xx + yy + zz;
  if (!(trace > 0))
  {
    return Eigen::Vector3d::UnitZ();  // no direction at all: a point
  }

  // Each step squares the ratio between eigenvalues. With only one left, the trace
  // of the square of a matrix with unit trace is one:
  constexpr int    MAX_STEPS     = 5;
  constexpr double ONLY_ONE_LEFT = 1.0 - 1e-3;
  for (int i = 0; i < MAX_STEPS; i++)
  {
    const double f = 1.0 / trace;

    const double nxx = f * xx;
    const double nxy = f * xy;
    const double nxz = f * xz;
    const double nyy = f * yy;
    const double nyz = f * yz;
    const double nzz = f * zz;

    xx    = nxx * nxx + nxy * nxy + nxz * nxz;
    xy    = nxx * nxy + nxy * nyy + nxz * nyz;
    xz    = nxx * nxz + nxy * nyz + nxz * nzz;
    yy    = nxy * nxy + nyy * nyy + nyz * nyz;
    yz    = nxy * nxz + nyy * nyz + nyz * nzz;
    zz    = nxz * nxz + nyz * nyz + nzz * nzz;
    trace = xx + yy + zz;
    if (trace > ONLY_ONE_LEFT)
    {
      break;
    }
  }

  // All the columns are along it: the longest one.
  if (xx >= yy && xx >= zz)
  {
    return Eigen::Vector3d(xx, xy, xz).normalized();
  }
  if (yy >= zz)
  {
    return Eigen::Vector3d(xy, yy, yz).normalized();
  }
  return Eigen::Vector3d(xz, yz, zz).normalized();
}

/** The least `inPlaneWeight` for which the matrix of turnedDiscPairInformation()
 *  is still positive definite in single precision, up to 1.
 *
 *  Its largest eigenvalue is up to 1/(2 lambda), so rounding changes the others by
 *  up to epsilon/(4 lambda), and the smallest one is half the weight, or more. */
inline double minInPlaneWeight(double lambda)
{
  constexpr double MARGIN = 1.5;
  constexpr double EPS    = std::numeric_limits<float>::epsilon();
  return lambda > 0 ? std::min(1.0, MARGIN * EPS / (2.0 * lambda)) : 1.0;
}

/** Information matrix of a pair of discs, `(C1 + C2)^-1`, turned by the shortest
 *  rotation that takes its strongest axis to `n`.
 *
 *  The axes of the sum of two discs are the bisectors of their normals, `n1` and
 *  `n2`, and the line common to both planes. All vectors must be unit ones.
 *
 *  The information along the two other axes is multiplied by `inPlaneWeight`. */
inline Eigen::Matrix3d turnedDiscPairInformation(
    const Eigen::Vector3d& n1, const Eigen::Vector3d& n2, const Eigen::Vector3d& n, double lambda,
    double inPlaneWeight = 1.0)
{
  // The sign of a normal is arbitrary: take both, and n, to the same side.
  const double          cosine    = std::clamp(n1.dot(n2), -1.0, 1.0);
  const Eigen::Vector3d n2s       = cosine < 0 ? Eigen::Vector3d(-n2) : n2;
  const Eigen::Vector3d strongest = (n1 + n2s).normalized();
  const Eigen::Vector3d ns        = strongest.dot(n) < 0 ? Eigen::Vector3d(-n) : n;

  // Eigenvalues of (C1 + C2)^-1: along the bisector of both normals, along the
  // other bisector, and 1/2 along the common line.
  // (this form of the first one keeps lambda even if it is below the epsilon)
  const double k         = 1.0 - lambda;
  const double infoFirst = 1.0 / (2.0 * lambda + k * (1.0 - std::abs(cosine)));
  const double infoOther = inPlaneWeight / (2.0 - k * (1.0 - std::abs(cosine)));
  const double infoLine  = inPlaneWeight * 0.5;

  Eigen::Matrix3d info =
      infoLine * Eigen::Matrix3d::Identity() + (infoFirst - infoLine) * ns * ns.transpose();

  // The other bisector, unless both normals are the same:
  Eigen::Vector3d  other     = n1 - n2s;
  const double     otherSqr  = other.squaredNorm();
  constexpr double MIN_OTHER = 1e-12;
  if (otherSqr > MIN_OTHER)
  {
    // Rotation from `strongest` to `ns`, of a vector orthogonal to the first one:
    other -= (other.dot(ns) / (1.0 + strongest.dot(ns))) * (strongest + ns);
    info += ((infoOther - infoLine) / otherSqr) * other * other.transpose();
  }
  return info;
}

}  // namespace mola::internal
