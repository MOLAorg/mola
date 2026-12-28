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
 *  direction in their plane is as good, and a mixture of both comes out. */
inline Eigen::Vector3d smallestAxis(const Eigen::Matrix3d& matrix)
{
  // The adjugate of the matrix of a perfect line is zero. Adding a multiple of the
  // identity avoids it, and does not change any eigenvector:
  constexpr double MIN_RATIO = 1e-6;
  Eigen::Matrix3d  m         = matrix;
  m.diagonal().array() += MIN_RATIO * matrix.trace();

  // The columns of the adjugate of a symmetric matrix:
  Eigen::Matrix3d a;
  a.col(0) = m.col(1).cross(m.col(2));
  a.col(1) = m.col(2).cross(m.col(0));
  a.col(2) = m.col(0).cross(m.col(1));

  double trace = a.trace();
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
    a *= 1.0 / trace;
    a     = (a * a).eval();
    trace = a.trace();
    if (trace > ONLY_ONE_LEFT)
    {
      break;
    }
  }

  Eigen::Index k = 0;
  a.diagonal().maxCoeff(&k);
  return a.col(k).normalized();
}

/** Information matrix of a pair of discs, `(C1 + C2)^-1`, turned by the shortest
 *  rotation that takes its strongest axis to `n`.
 *
 *  The axes of the sum of two discs are the bisectors of their normals, `n1` and
 *  `n2`, and the line common to both planes. All vectors must be unit ones. */
inline Eigen::Matrix3d turnedDiscPairInformation(
    const Eigen::Vector3d& n1, const Eigen::Vector3d& n2, const Eigen::Vector3d& n, double lambda)
{
  // The sign of a normal is arbitrary: take both, and n, to the same side.
  const double          cosine    = std::clamp(n1.dot(n2), -1.0, 1.0);
  const Eigen::Vector3d n2s       = cosine < 0 ? Eigen::Vector3d(-n2) : n2;
  const Eigen::Vector3d strongest = (n1 + n2s).normalized();
  const Eigen::Vector3d ns        = strongest.dot(n) < 0 ? Eigen::Vector3d(-n) : n;

  // Eigenvalues of (C1 + C2)^-1: along the bisector of both normals, along the
  // other bisector, and 1/2 along the common line.
  // (this form of the first one keeps lambda even if it is below the epsilon)
  const double     k         = 1.0 - lambda;
  const double     infoFirst = 1.0 / (2.0 * lambda + k * (1.0 - std::abs(cosine)));
  const double     infoOther = 1.0 / (2.0 - k * (1.0 - std::abs(cosine)));
  constexpr double INFO_LINE = 0.5;

  Eigen::Matrix3d info =
      INFO_LINE * Eigen::Matrix3d::Identity() + (infoFirst - INFO_LINE) * ns * ns.transpose();

  // The other bisector, unless both normals are the same:
  Eigen::Vector3d  other     = n1 - n2s;
  const double     otherSqr  = other.squaredNorm();
  constexpr double MIN_OTHER = 1e-12;
  if (otherSqr > MIN_OTHER)
  {
    // Rotation from `strongest` to `ns`, of a vector orthogonal to the first one:
    other -= (other.dot(ns) / (1.0 + strongest.dot(ns))) * (strongest + ns);
    info += ((infoOther - INFO_LINE) / otherSqr) * other * other.transpose();
  }
  return info;
}

}  // namespace mola::internal
