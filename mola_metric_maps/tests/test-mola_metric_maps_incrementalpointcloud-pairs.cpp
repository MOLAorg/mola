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
 * @file   test-mola_metric_maps_incrementalpointcloud-pairs.cpp
 * @brief  The information of the cov-to-cov pairs of mola::IncrementalPointCloud:
 *         their joint direction, and the weight of new surfaces
 * @author Jose Luis Blanco Claraco
 * @date   Dec 28, 2026
 */

#include <mola_metric_maps/IncrementalPointCloud.h>
#include <mrpt/config/CConfigFileMemory.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/random/RandomGenerators.h>
#include <mrpt/serialization/CArchive.h>

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <tuple>
#include <utility>
#include <vector>

#include "../src/IncrementalKDTree.h"
#include "../src/covariance_shape.h"
#include "../src/joint_direction.h"

namespace
{
using mola::IncrementalPointCloud;
using mrpt::poses::CPose3D;

mrpt::random::CRandomGenerator rng;

constexpr double LAMBDA           = 1e-3;
constexpr double NEW_SURFACE_PATH = 0.22;

Eigen::Vector3d randomUnitVector()
{
  Eigen::Vector3d v;
  do
  {
    v = {rng.drawGaussian1D(0, 1), rng.drawGaussian1D(0, 1), rng.drawGaussian1D(0, 1)};
  } while (v.norm() < 0.1);
  return v.normalized();
}

Eigen::Matrix3d discOf(const Eigen::Vector3d& normal)
{
  return Eigen::Matrix3d::Identity() - (1.0 - LAMBDA) * normal * normal.transpose();
}

/// Between two lines, whatever their signs.
double angleBetween(const Eigen::Vector3d& a, const Eigen::Vector3d& b)
{
  return mrpt::RAD2DEG(std::atan2(a.cross(b).norm(), std::abs(a.dot(b))));
}

// -------------------------------------------------------------------------
void test_smallest_axis_and_disc_normal()
{
  for (int i = 0; i < 1000; i++)
  {
    // The smallest eigenvalue is well below the next one, as in a surface:
    const Eigen::Vector3d    n = randomUnitVector();
    const Eigen::Quaterniond q = Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitX(), n);
    const Eigen::Vector3d    values(
           rng.drawUniform(0.0, 1.0), rng.drawUniform(2.0, 1000.0), rng.drawUniform(2.0, 1000.0));
    const Eigen::Matrix3d R = q.toRotationMatrix();
    const Eigen::Matrix3d m = R * values.asDiagonal() * R.transpose();
    ASSERT_LT_(angleBetween(mola::internal::smallestAxis(m), n), 1e-3);

    const Eigen::Matrix3f disc = mola::internal::shapePointCovariance(m, LAMBDA).cast<float>();
    ASSERT_LT_(angleBetween(mola::internal::discNormal(disc).cast<double>(), n), 0.01);
  }

  // A perfect line: any direction orthogonal to it, never its own.
  for (int i = 0; i < 100; i++)
  {
    const Eigen::Vector3d line = i < 3 ? Eigen::Vector3d::Unit(i).eval() : randomUnitVector();
    const Eigen::Vector3d axis = mola::internal::smallestAxis(1000.0 * line * line.transpose());
    ASSERT_NEAR_(axis.norm(), 1.0, 1e-9);
    ASSERT_NEAR_(axis.dot(line), 0.0, 1e-3);
  }

  // Without any direction, still a unit vector:
  ASSERT_NEAR_(mola::internal::smallestAxis(Eigen::Matrix3d::Zero()).norm(), 1.0, 1e-9);
  ASSERT_NEAR_(mola::internal::smallestAxis(Eigen::Matrix3d::Identity()).norm(), 1.0, 1e-9);
}

// The closed form, against the decomposition of the sum of both covariances:
void test_turned_information()
{
  for (int i = 0; i < 1000; i++)
  {
    const Eigen::Vector3d n1 = randomUnitVector();
    // Also equal and opposite normals:
    const Eigen::Vector3d n2 = i % 10 == 0 ? n1 : (i % 10 == 1 ? (-n1).eval() : randomUnitVector());
    const Eigen::Vector3d n  = randomUnitVector();

    const Eigen::Matrix3d                                gicp = (discOf(n1) + discOf(n2)).inverse();
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> before(gicp);

    const Eigen::Matrix3d info = mola::internal::turnedDiscPairInformation(n1, n2, n, LAMBDA);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> after(info);

    // Same eigenvalues, and the strongest axis along `n`:
    ASSERT_LT_((before.eigenvalues() - after.eigenvalues()).norm(), 1e-6 * gicp.norm());
    const double gap = before.eigenvalues()[2] - before.eigenvalues()[1];
    if (gap < 0.1)
    {
      continue;  // two orthogonal normals: no strongest axis
    }
    ASSERT_LT_(angleBetween(after.eigenvectors().col(2), n), 1e-3);

    // The signs of the normals do not matter:
    for (const double s1 : {-1.0, 1.0})
    {
      for (const double s2 : {-1.0, 1.0})
      {
        const auto other = mola::internal::turnedDiscPairInformation(s1 * n1, s2 * n2, -n, LAMBDA);
        ASSERT_LT_((other - info).norm(), 1e-6 * gicp.norm());
      }
    }

    // Nothing to turn: as GICP.
    const auto same =
        mola::internal::turnedDiscPairInformation(n1, n2, before.eigenvectors().col(2), LAMBDA);
    ASSERT_LT_((same - gicp).norm(), 1e-6 * gicp.norm());
  }
}

// Less information along the surfaces: only the two smallest eigenvalues change.
void test_turned_information_in_plane_weight()
{
  constexpr double WEIGHT = 0.01;
  for (int i = 0; i < 1000; i++)
  {
    const Eigen::Vector3d n1   = randomUnitVector();
    const Eigen::Vector3d n2   = i % 10 == 0 ? n1 : randomUnitVector();
    const Eigen::Vector3d n    = randomUnitVector();
    const Eigen::Matrix3d full = mola::internal::turnedDiscPairInformation(n1, n2, n, LAMBDA);
    const Eigen::Matrix3d info =
        mola::internal::turnedDiscPairInformation(n1, n2, n, LAMBDA, WEIGHT);

    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> before(full);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> after(info);
    const Eigen::Vector3d                                expected =
        before.eigenvalues().cwiseProduct(Eigen::Vector3d(WEIGHT, WEIGHT, 1.0));
    ASSERT_LT_((after.eigenvalues() - expected).norm(), 1e-6 * full.norm());
    ASSERT_LT_(angleBetween(after.eigenvectors().col(2), n), 1e-3);
  }
}

// With the least weight, the matrix must still be positive definite once in floats:
void test_turned_information_least_in_plane_weight()
{
  for (const double lambda : {1e-2, 1e-3, 1e-4, 1e-5})
  {
    const double weight = mola::internal::minInPlaneWeight(lambda);
    ASSERT_GT_(weight, 0.0);
    ASSERT_LT_(weight, 1.0);
    for (int i = 0; i < 20000; i++)
    {
      const Eigen::Vector3d n1 = randomUnitVector();
      const Eigen::Vector3d n2 = i % 2 == 0 ? n1 : randomUnitVector();
      const Eigen::Vector3d n  = i % 4 < 2 ? n1 : randomUnitVector();
      const Eigen::Matrix3d info =
          mola::internal::turnedDiscPairInformation(n1, n2, n, lambda, weight)
              .cast<float>()
              .cast<double>();
      ASSERT_GT_(Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(info).eigenvalues()[0], 0.0);
    }
  }
  // Nothing to say in floats, or no regularization: as in GICP.
  ASSERT_EQUAL_(mola::internal::minInPlaneWeight(1e-12), 1.0);
  ASSERT_EQUAL_(mola::internal::minInPlaneWeight(0.0), 1.0);
}

// As shapePointCovariance(), it must work with a lambda below the double epsilon:
void test_turned_information_tiny_lambda()
{
  constexpr double      TINY = 1e-20;
  const Eigen::Vector3d n    = Eigen::Vector3d::UnitZ();
  const auto            info = mola::internal::turnedDiscPairInformation(n, n, n, TINY);
  ASSERT_(info.allFinite());
  ASSERT_NEAR_(info(2, 2) * 2.0 * TINY, 1.0, 1e-6);
  ASSERT_NEAR_(info(0, 0), 0.5, 1e-9);
}

// -------------------------------------------------------------------------
mp2p_icp::MatchedPointWithCovList pairsOf(
    const IncrementalPointCloud& global, const IncrementalPointCloud& local, const CPose3D& pose)
{
  constexpr float                   MAX_DISTANCE = 0.5f;
  mp2p_icp::MatchedPointWithCovList out;
  global.nn_search_cov2cov(local, pose, MAX_DISTANCE, out);
  return out;
}

/// A square patch of a horizontal plane through the origin, tilted about y. Its points are
/// not in a perfect grid, or many neighbors would be at the same distance.
void insertPatch(IncrementalPointCloud& map, double tiltDeg, double noise)
{
  constexpr int    HALF_SIDE = 15;
  constexpr double SPACING   = 0.1;
  constexpr double JITTER    = 0.03;

  const auto tilt = CPose3D::FromXYZYawPitchRoll(0, 0, 0, 0, mrpt::DEG2RAD(tiltDeg), 0);
  for (int ix = -HALF_SIDE; ix <= HALF_SIDE; ix++)
  {
    for (int iy = -HALF_SIDE; iy <= HALF_SIDE; iy++)
    {
      const double jitterX = rng.drawUniform(-JITTER, JITTER);
      const double jitterY = rng.drawUniform(-JITTER, JITTER);
      const auto   p       = tilt.composePoint(mrpt::math::TPoint3D(
                  ix * SPACING + jitterX, iy * SPACING + jitterY, rng.drawGaussian1D(0, noise)));
      map.insertPoint(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z));
    }
  }
}

double meanAngleToVertical(const mp2p_icp::MatchedPointWithCovList& pairs)
{
  double sum = 0;
  for (const auto& p : pairs)
  {
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(p.cov_inv.asEigen().cast<double>());
    sum += angleBetween(es.eigenvectors().col(2), Eigen::Vector3d::UnitZ());
  }
  return sum / static_cast<double>(pairs.size());
}

// A well-known horizontal plane in the map, and a rough and tilted one in the scan:
// the direction of the pairs must be that of the first one.
void test_joint_direction()
{
  constexpr double SCAN_TILT_DEG = 10.0;

  IncrementalPointCloud global;
  insertPatch(global, 0, 1e-3);
  IncrementalPointCloud local;
  insertPatch(local, SCAN_TILT_DEG, 0.03);

  ASSERT_(global.creationOptions.joint_pair_direction);
  const auto joint = pairsOf(global, local, CPose3D::Identity());
  ASSERT_GT_(joint.size(), 500U);
  ASSERT_LT_(meanAngleToVertical(joint), 0.2 * SCAN_TILT_DEG);

  const auto enableIn = [](IncrementalPointCloud& map, bool enable)
  {
    auto opts                 = map.creationOptions;
    opts.joint_pair_direction = enable;
    map.trySetCreationOptions(opts);
  };

  // As in GICP, it is halfway between both:
  enableIn(global, false);
  enableIn(local, false);
  const auto gicp = pairsOf(global, local, CPose3D::Identity());
  ASSERT_GT_(meanAngleToVertical(gicp), 0.4 * SCAN_TILT_DEG);

  // The pairs are the same ones, and so are their eigenvalues:
  ASSERT_EQUAL_(joint.size(), gicp.size());
  for (size_t i = 0; i < joint.size(); i++)
  {
    ASSERT_EQUAL_(joint[i].local_idx, gicp[i].local_idx);
    ASSERT_EQUAL_(joint[i].global_idx, gicp[i].global_idx);
    ASSERT_NEAR_(joint[i].cov_inv.norm(), gicp[i].cov_inv.norm(), 0.02f * gicp[i].cov_inv.norm());
  }

  // It takes the option in both sides:
  const auto assertAsGICP = [&]()
  {
    const auto pairs = pairsOf(global, local, CPose3D::Identity());
    ASSERT_EQUAL_(pairs.size(), gicp.size());
    for (size_t i = 0; i < pairs.size(); i++)
    {
      ASSERT_(pairs[i].cov_inv == gicp[i].cov_inv);
    }
  };
  enableIn(global, true);
  assertAsGICP();
  enableIn(global, false);
  enableIn(local, true);
  assertAsGICP();

  // And the same regularization in both:
  const auto setLambda = [](IncrementalPointCloud& map, double lambda)
  {
    auto opts                        = map.creationOptions;
    opts.plane_regularization_lambda = lambda;
    map.trySetCreationOptions(opts);
  };
  setLambda(local, 0.1);
  const auto others = pairsOf(global, local, CPose3D::Identity());
  enableIn(global, true);
  const auto othersEnabled = pairsOf(global, local, CPose3D::Identity());
  for (size_t i = 0; i < others.size(); i++)
  {
    ASSERT_(others[i].cov_inv == othersEnabled[i].cov_inv);
  }
  setLambda(local, LAMBDA);

  // Enabled again, with the maps already in use:
  enableIn(global, true);
  const auto again = pairsOf(global, local, CPose3D::Identity());
  for (size_t i = 0; i < again.size(); i++)
  {
    ASSERT_(again[i].cov_inv == joint[i].cov_inv);
  }
}

// The option changes the pairs of two planes only along them, and no other pair:
void test_in_plane_weight()
{
  constexpr double WEIGHT = 0.01;

  const auto pairsWith = [](double weight, bool joint)
  {
    IncrementalPointCloud map;
    map.creationOptions.pair_in_plane_weight = weight;
    map.creationOptions.joint_pair_direction = joint;
    rng.randomize(1234);
    insertPatch(map, 0, 1e-3);
    return pairsOf(map, map, CPose3D::Identity());
  };

  const auto full = pairsWith(1.0, true);
  const auto less = pairsWith(WEIGHT, true);
  ASSERT_GT_(full.size(), 500U);
  ASSERT_EQUAL_(full.size(), less.size());
  for (size_t i = 0; i < full.size(); i++)
  {
    const auto            f = full[i].cov_inv.asEigen();
    const auto            l = less[i].cov_inv.asEigen();
    const Eigen::Vector3f x = Eigen::Vector3f::UnitX();
    const Eigen::Vector3f z = Eigen::Vector3f::UnitZ();
    ASSERT_LT_(x.dot(l * x), 0.5f * x.dot(f * x));
    ASSERT_NEAR_(z.dot(l * z), z.dot(f * z), 0.02f * z.dot(f * z));
  }

  // Not used in the pairs made as in GICP:
  const auto gicp     = pairsWith(1.0, false);
  const auto gicpLess = pairsWith(WEIGHT, false);
  ASSERT_EQUAL_(gicp.size(), gicpLess.size());
  for (size_t i = 0; i < gicp.size(); i++)
  {
    ASSERT_(gicp[i].cov_inv == gicpLess[i].cov_inv);
  }

  for (const double wrong : {0.0, -0.1, 1.1, std::numeric_limits<double>::quiet_NaN()})
  {
    bool refused = false;
    try
    {
      pairsWith(wrong, true);
    }
    catch (const std::exception&)
    {
      refused = true;
    }
    ASSERT_(refused);
  }
}

/// The nearest points of a map to one of them, itself included, by going through all.
Eigen::Matrix3Xd neighborsOf(const IncrementalPointCloud& map, const Eigen::Vector3d& p)
{
  const auto& xs = map.getPointsBufferRef_x();
  const auto& ys = map.getPointsBufferRef_y();
  const auto& zs = map.getPointsBufferRef_z();

  std::vector<std::pair<double, Eigen::Vector3d>> all;
  for (size_t i = 0; i < xs.size(); i++)
  {
    const Eigen::Vector3d q(xs[i], ys[i], zs[i]);
    all.emplace_back((q - p).norm(), q);
  }
  std::sort(all.begin(), all.end(), [](const auto& a, const auto& b) { return a.first < b.first; });

  const size_t n = map.creationOptions.k_correspondences_for_cov;
  ASSERT_LT_(all.at(n - 1).first, map.creationOptions.max_distance_for_cov);
  Eigen::Matrix3Xd out(3, n);
  for (size_t i = 0; i < n; i++)
  {
    out.col(static_cast<Eigen::Index>(i)) = all[i].second;
  }
  return out;
}

/// Their covariance over the variance of their noise.
Eigen::Matrix3d spreadOf(const Eigen::Matrix3Xd& points)
{
  const Eigen::Matrix3Xd d   = points.colwise() - points.rowwise().mean();
  const Eigen::Matrix3d  cov = d * d.transpose() / points.cols();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
  return cov / (es.eigenvalues()[0] + LAMBDA * es.eigenvalues()[2]);
}

// Each pair, against the fit to the neighbors of both sides found by brute force, for scans
// in any pose:
void test_joint_direction_against_brute_force()
{
  for (int i = 0; i < 10; i++)
  {
    IncrementalPointCloud global;
    insertPatch(global, 0, 0.01);
    IncrementalPointCloud patch;
    insertPatch(patch, 5.0, 0.02);

    // The scan has the same points, seen from another pose:
    const auto pose = CPose3D::FromXYZYawPitchRoll(
        rng.drawUniform(-5.0, 5.0), rng.drawUniform(-5.0, 5.0), rng.drawUniform(-5.0, 5.0),
        rng.drawUniform(-3.0, 3.0), rng.drawUniform(-1.5, 1.5), rng.drawUniform(-3.0, 3.0));
    IncrementalPointCloud local;
    for (size_t k = 0; k < patch.size(); k++)
    {
      float x = 0;
      float y = 0;
      float z = 0;
      patch.getPointFast(k, x, y, z);
      const auto p = pose.inverseComposePoint(mrpt::math::TPoint3D(x, y, z));
      local.insertPoint(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z));
    }

    const auto            pairs = pairsOf(global, local, pose);
    const Eigen::Matrix3d R     = pose.getRotationMatrix().asEigen();
    ASSERT_GT_(pairs.size(), 500U);
    for (size_t k = 0; k < pairs.size(); k += 50)
    {
      const auto&           p = pairs[k];
      const Eigen::Vector3d g(p.global.x, p.global.y, p.global.z);
      const Eigen::Vector3d l(p.local.x, p.local.y, p.local.z);

      const Eigen::Matrix3d both =
          spreadOf(neighborsOf(global, g)) + R * spreadOf(neighborsOf(local, l)) * R.transpose();
      const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> fit(both);
      const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> info(p.cov_inv.asEigen().cast<double>());
      ASSERT_LT_(angleBetween(info.eigenvectors().col(2), fit.eigenvectors().col(0)), 0.2);
    }

    // The information does not depend on the frame of the scan. A few pairs may change, if
    // rounding makes another point the last one of the neighbors:
    const auto reference = pairsOf(global, patch, CPose3D::Identity());
    ASSERT_EQUAL_(reference.size(), pairs.size());
    size_t different = 0;
    for (size_t k = 0; k < pairs.size(); k++)
    {
      ASSERT_EQUAL_(reference[k].local_idx, pairs[k].local_idx);
      const float difference = (reference[k].cov_inv - pairs[k].cov_inv).norm();
      different += difference > 0.001f * reference[k].cov_inv.norm() ? 1 : 0;
    }
    ASSERT_LT_(different, pairs.size() / 100);
  }
}

// Without plane regularization there are no discs, and with isolated points no planes:
void test_joint_direction_without_planes()
{
  const auto pairsWith = [](bool joint, double lambda, float spacing)
  {
    IncrementalPointCloud map;
    map.creationOptions.joint_pair_direction        = joint;
    map.creationOptions.plane_regularization_lambda = lambda;
    for (int ix = 0; ix < 10; ix++)
    {
      for (int iy = 0; iy < 10; iy++)
      {
        const auto x = static_cast<float>(ix) * spacing;
        const auto y = static_cast<float>(iy) * spacing;
        map.insertPoint(x, y, 0.1f * std::sin(x + y));
      }
    }
    return pairsOf(map, map, CPose3D::Identity());
  };
  constexpr float DENSE    = 0.1f;
  constexpr float ISOLATED = 3.0f;  // farther than max_distance_for_cov

  for (const auto& [lambda, spacing] :
       {std::make_pair(0.0, DENSE), std::make_pair(1.0, DENSE), std::make_pair(LAMBDA, ISOLATED)})
  {
    const auto with    = pairsWith(true, lambda, spacing);
    const auto without = pairsWith(false, lambda, spacing);
    ASSERT_EQUAL_(with.size(), 100U);
    ASSERT_EQUAL_(without.size(), 100U);
    for (size_t i = 0; i < with.size(); i++)
    {
      ASSERT_(with[i].cov_inv == without[i].cov_inv);
    }
  }
}

// -------------------------------------------------------------------------
/// A wall parallel to the plane xz, 1 m high, whose number of points is that of columns by 11.
struct Wall
{
  double y       = 0;
  int    columns = 0;
  double startX  = 0;

  static constexpr int ROWS = 11;

  [[nodiscard]] size_t size() const { return static_cast<size_t>(columns * ROWS); }
};

void addWall(mrpt::maps::CPointsMap& pts, const Wall& w, const CPose3D& sensor)
{
  constexpr double SPACING = 0.1;
  for (int c = 0; c < w.columns; c++)
  {
    for (int r = 0; r < Wall::ROWS; r++)
    {
      const auto p = sensor.inverseComposePoint(
          mrpt::math::TPoint3D(w.startX + c * SPACING, w.y, r * SPACING));
      pts.insertPoint(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z));
    }
  }
}

/// What a sensor in the given pose sees of some walls goes into the map.
void observe(IncrementalPointCloud& map, const std::vector<Wall>& walls, const CPose3D& sensor)
{
  map.creationOptions.new_surface_path = NEW_SURFACE_PATH;

  auto obs        = mrpt::obs::CObservationPointCloud::Create();
  obs->pointcloud = mrpt::maps::CSimplePointsMap::Create();
  for (const auto& w : walls)
  {
    addWall(*obs->pointcloud, w, sensor);
  }
  map.insertObservation(*obs, sensor);
}

/// The weight of the pairs of each wall, with respect to those of the same map
/// without this feature. All the pairs of a wall must have the same one. The scan is paired
/// from another pose if there is an error in it.
std::vector<double> weightsOfWalls(
    IncrementalPointCloud& map, const std::vector<Wall>& walls, const CPose3D& sensor,
    const CPose3D& poseError = CPose3D::Identity())
{
  const CPose3D pose = sensor + poseError;

  IncrementalPointCloud scan;
  for (const auto& w : walls)
  {
    addWall(scan, w, sensor);
  }

  const auto with = pairsOf(map, scan, pose);

  map.creationOptions.new_surface_path = 0;
  const auto without                   = pairsOf(map, scan, pose);
  map.creationOptions.new_surface_path = NEW_SURFACE_PATH;

  ASSERT_EQUAL_(with.size(), scan.size());
  ASSERT_EQUAL_(without.size(), scan.size());

  std::vector<double> weights;
  size_t              i = 0;
  for (const auto& w : walls)
  {
    const auto weightOf = [&](size_t k)
    { return static_cast<double>(with[k].cov_inv.norm() / without[k].cov_inv.norm()); };
    weights.push_back(weightOf(i));
    for (const size_t end = i + w.size(); i < end; i++)
    {
      ASSERT_NEAR_(weightOf(i), weights.back(), 1e-3);
    }
  }
  return weights;
}

CPose3D sensorAt(double x) { return CPose3D::FromTranslation(x, 0, 0.5); }

constexpr double NEGLIGIBLE = 1e-5;
constexpr double TOLERANCE  = 1e-3;

void setIndex(IncrementalPointCloud& map, mola::PointIndexType type)
{
  auto opts          = map.creationOptions;
  opts.index_type    = type;
  opts.async_rebuild = false;
  map.trySetCreationOptions(opts);
}

void test_new_surfaces(mola::PointIndexType type)
{
  const Wall known{5.0, 40};
  const Wall small{-5.0, 10};
  const Wall large{-5.0, 100};

  // A new surface with fewer points than the known one says nothing:
  {
    IncrementalPointCloud map;
    setIndex(map, type);
    observe(map, {known}, sensorAt(0));
    observe(map, {known, small}, sensorAt(1.0));

    // The new points of the known wall are paired as the old ones, since there is
    // an old one near:
    auto w = weightsOfWalls(map, {known, small}, sensorAt(1.0));
    ASSERT_NEAR_(w[0], 1.0, TOLERANCE);
    ASSERT_LT_(w[1], NEGLIGIBLE);
    ASSERT_GT_(w[1], 0.0);  // the solver needs a positive definite matrix

    // Until the sensor has moved away enough, also without more insertions:
    w = weightsOfWalls(map, {known, small}, sensorAt(1.2));
    ASSERT_LT_(w[1], NEGLIGIBLE);
    w = weightsOfWalls(map, {known, small}, sensorAt(1.25));
    ASSERT_NEAR_(w[0], 1.0, TOLERANCE);
    ASSERT_NEAR_(w[1], 1.0, TOLERANCE);

    // It is the path that counts, not how far the sensor is:
    observe(map, {known}, sensorAt(1.2));
    observe(map, {known}, sensorAt(1.0));
    w = weightsOfWalls(map, {known, small}, sensorAt(1.0));
    ASSERT_NEAR_(w[1], 1.0, TOLERANCE);
  }

  // With more points, by its excess over the rest:
  {
    IncrementalPointCloud map;
    setIndex(map, type);
    observe(map, {known}, sensorAt(0));
    observe(map, {large}, sensorAt(1.0));
    const auto w = weightsOfWalls(map, {known, large}, sensorAt(1.0));
    ASSERT_NEAR_(w[0], 1.0, TOLERANCE);
    ASSERT_NEAR_(w[1], 1.0 - 40.0 / 100.0, TOLERANCE);
  }

  // A new wall in front of a known one is new only if they are farther apart than the
  // path, measured from the points of the scan:
  for (const auto& [distance, shift, isNew] :
       {std::make_tuple(0.15, 0.0, false), std::make_tuple(0.30, 0.0, true),
        std::make_tuple(0.20, 0.0, false), std::make_tuple(0.20, -0.04, true)})
  {
    const Wall inFront{known.y - distance, 10};
    const Wall other{-5.0, 40};

    IncrementalPointCloud map;
    setIndex(map, type);
    observe(map, {known, other}, sensorAt(0));
    observe(map, {inFront}, sensorAt(1.0));

    const auto w =
        weightsOfWalls(map, {other, inFront}, sensorAt(1.0), CPose3D::FromTranslation(0, shift, 0));
    ASSERT_NEAR_(w[0], 1.0, TOLERANCE);
    if (isNew)
    {
      ASSERT_LT_(w[1], NEGLIGIBLE);
    }
    else
    {
      ASSERT_NEAR_(w[1], 1.0, TOLERANCE);
    }
  }

  // Each call only counts, and only changes, its own pairs:
  {
    IncrementalPointCloud map;
    setIndex(map, type);
    observe(map, {known}, sensorAt(0));
    observe(map, {large}, sensorAt(1.0));
    IncrementalPointCloud scan;
    addWall(scan, known, sensorAt(1.0));
    addWall(scan, large, sensorAt(1.0));

    const auto                        once = pairsOf(map, scan, sensorAt(1.0));
    mp2p_icp::MatchedPointWithCovList twice;
    map.nn_search_cov2cov(scan, sensorAt(1.0), 0.5f, twice);
    map.nn_search_cov2cov(scan, sensorAt(1.0), 0.5f, twice);
    ASSERT_EQUAL_(twice.size(), 2 * once.size());
    for (size_t i = 0; i < twice.size(); i++)
    {
      ASSERT_(twice[i].cov_inv == once[i % once.size()].cov_inv);
    }
  }

  // If all is new, as at the start, nothing changes:
  {
    IncrementalPointCloud map;
    setIndex(map, type);
    observe(map, {known, small}, sensorAt(0));
    const auto w = weightsOfWalls(map, {known, small}, sensorAt(0));
    ASSERT_NEAR_(w[0], 1.0, TOLERANCE);
    ASSERT_NEAR_(w[1], 1.0, TOLERANCE);
  }
}

void test_age_of_points_is_kept()
{
  const Wall known{5.0, 40};
  const Wall small{-5.0, 10};

  const auto createMap = [&]()
  {
    auto map = IncrementalPointCloud::Create();
    observe(*map, {known}, sensorAt(0));
    observe(*map, {small}, sensorAt(1.0));
    return map;
  };

  // A change of the frame of the map does not change the age of its points, also with
  // slots of removed points:
  for (const bool freeSlots : {false, true})
  {
    const auto    map = createMap();
    const CPose3D T(10.0, -20.0, 0, 0, 0, 0);
    if (freeSlots)
    {
      observe(*map, {Wall{40.0, 5}}, sensorAt(1.0));
      map->keepOnlyPointsNear({0, 0, 0}, 20.0);
      ASSERT_GT_(map->recyclableSlotCount(), 0U);
    }
    map->changeCoordinatesReference(T);

    const Wall knownMoved{known.y - 20.0, known.columns, 10.0};
    const Wall smallMoved{small.y - 20.0, small.columns, 10.0};

    auto w = weightsOfWalls(*map, {knownMoved, smallMoved}, T + sensorAt(1.0));
    ASSERT_NEAR_(w[0], 1.0, TOLERANCE);
    ASSERT_LT_(w[1], NEGLIGIBLE);
    w = weightsOfWalls(*map, {knownMoved, smallMoved}, T + sensorAt(1.25));
    ASSERT_NEAR_(w[1], 1.0, TOLERANCE);
  }

  // Through the base class, the map does not know where the sensor is in the new frame:
  // its points do not get old for that.
  {
    const auto    map = createMap();
    const CPose3D T(100.0, 0, 0, 0, 0, 0);
    static_cast<mrpt::maps::CPointsMap&>(*map).changeCoordinatesReference(T);
    const auto w = weightsOfWalls(
        *map, {Wall{known.y, known.columns, 100.0}, Wall{small.y, small.columns, 100.0}},
        T + sensorAt(1.0));
    ASSERT_NEAR_(w[0], 1.0, TOLERANCE);
    ASSERT_LT_(w[1], NEGLIGIBLE);
  }

  // Points added without any pose of the sensor have no age, so they are never new:
  {
    IncrementalPointCloud map;
    map.creationOptions.new_surface_path = NEW_SURFACE_PATH;
    addWall(map, known, CPose3D::Identity());
    ASSERT_EQUAL_(map.point_count(), known.size());
    addWall(map, small, CPose3D::Identity());
    const auto w = weightsOfWalls(map, {known, small}, sensorAt(0));
    ASSERT_NEAR_(w[0], 1.0, TOLERANCE);
    ASSERT_NEAR_(w[1], 1.0, TOLERANCE);
  }

  // Nor does compacting it, with or without removed points, nor a change of its index:
  for (const bool removePoints : {false, true})
  {
    const auto map  = createMap();
    Wall       left = known;
    if (removePoints)
    {
      // Only the last columns of the known wall stay, and the small one comes again,
      // in other slots:
      constexpr int REMOVED = 11;
      left                  = {known.y, known.columns - REMOVED, 0.1 * REMOVED};
      map->keepOnlyPointsNear({51.05f, 0, 0}, 50.0);
      observe(*map, {small}, sensorAt(1.0));
    }
    ASSERT_EQUAL_(map->point_count(), left.size() + small.size());

    const auto check = [&]()
    {
      const auto w = weightsOfWalls(*map, {left, small}, sensorAt(1.0));
      ASSERT_NEAR_(w[0], 1.0, TOLERANCE);
      ASSERT_LT_(w[1], NEGLIGIBLE);
    };
    check();
    map->compact();
    check();
    setIndex(*map, mola::PointIndexType::KDTree);
    check();
  }

  // The points of a map that is loaded, or copied, are never new:
  {
    const auto              map = createMap();
    mrpt::io::CMemoryStream buf;
    auto                    arch = mrpt::serialization::archiveFrom(buf);
    arch << *map;
    buf.Seek(0);
    IncrementalPointCloud loaded;
    arch >> loaded;
    IncrementalPointCloud copied(*map);
    for (auto* m : {&loaded, &copied})
    {
      auto w = weightsOfWalls(*m, {known, small}, sensorAt(1.0));
      ASSERT_NEAR_(w[0], 1.0, TOLERANCE);
      ASSERT_NEAR_(w[1], 1.0, TOLERANCE);

      // But those added later are:
      const Wall another{-8.0, 10};
      observe(*m, {another}, sensorAt(1.0));
      w = weightsOfWalls(*m, {known, small, another}, sensorAt(1.0));
      ASSERT_NEAR_(w[0], 1.0, TOLERANCE);
      ASSERT_NEAR_(w[1], 1.0, TOLERANCE);
      ASSERT_LT_(w[2], NEGLIGIBLE);
    }
  }

  // The pose of the last insertion is forgotten if the contents are cleared or replaced, so
  // what is added later without a pose has no age either:
  for (const bool copyAnother : {false, true})
  {
    constexpr double FAR = 100.0;
    const Wall       first{5.0, 40, FAR};
    const Wall       second{-5.0, 10, FAR};

    IncrementalPointCloud map;
    observe(map, {first}, sensorAt(FAR));

    IncrementalPointCloud other;
    addWall(other, first, CPose3D::Identity());
    if (copyAnother)
    {
      map = other;
    }
    else
    {
      map.clear();
      map.insertAnotherMap(&other, CPose3D::Identity());
      ASSERT_EQUAL_(map.point_count(), first.size());
    }
    addWall(map, second, CPose3D::Identity());
    const auto w = weightsOfWalls(map, {first, second}, sensorAt(FAR));
    ASSERT_NEAR_(w[0], 1.0, TOLERANCE);
    ASSERT_NEAR_(w[1], 1.0, TOLERANCE);
  }

  // A point that takes the place of a removed one in memory has its own age:
  {
    constexpr double FAR = 1000.0;

    IncrementalPointCloud map;
    map.creationOptions.remove_points_farther_than = 50.0;
    observe(map, {Wall{5.0, 100}}, sensorAt(0));
    const Wall first{5.0, 40, FAR};
    const Wall second{-5.0, 10, FAR};
    observe(map, {first}, sensorAt(FAR));
    ASSERT_GT_(map.recyclableSlotCount(), second.size());
    observe(map, {second}, sensorAt(FAR + 1.0));
    ASSERT_EQUAL_(map.point_count(), first.size() + second.size());

    const auto w = weightsOfWalls(map, {first, second}, sensorAt(FAR + 1.0));
    ASSERT_NEAR_(w[0], 1.0, TOLERANCE);
    ASSERT_LT_(w[1], NEGLIGIBLE);
  }
}

// -------------------------------------------------------------------------
// The search of both indices, against going through all the neighbors:
void test_has_point_within()
{
  using mola::internal::IncrementalKDTree;

  constexpr uint32_t N = 5000;
  std::vector<float> xs(N);
  std::vector<float> ys(N);
  std::vector<float> zs(N);
  std::vector<float> values(N);
  for (uint32_t i = 0; i < N; i++)
  {
    xs[i]     = static_cast<float>(rng.drawUniform(-5.0, 5.0));
    ys[i]     = static_cast<float>(rng.drawUniform(-5.0, 5.0));
    zs[i]     = static_cast<float>(rng.drawUniform(-1.0, 1.0));
    values[i] = static_cast<float>(rng.drawUniform(0.0, 1.0));
  }

  for (const auto type : {IncrementalKDTree::Type::VoxelHash, IncrementalKDTree::Type::KDTree})
  {
    IncrementalKDTree::Params params;
    params.type          = type;
    params.voxel_size    = 1.0f;
    params.async_rebuild = false;
    const auto index     = IncrementalKDTree::Create(params);
    index->setPointBuffers(xs.data(), ys.data(), zs.data(), N);

    const float origin[3] = {0, 0, 0};
    ASSERT_(!index->hasPointWithin(origin, 1.0f, values.data(), 1.0f));
    index->addPoints(0, N - 1);

    size_t found = 0;
    for (int i = 0; i < 2000; i++)
    {
      const float q[3] = {
          static_cast<float>(rng.drawUniform(-6.0, 6.0)),
          static_cast<float>(rng.drawUniform(-6.0, 6.0)),
          static_cast<float>(rng.drawUniform(-2.0, 2.0))};
      const float radiusSqr = mrpt::square(static_cast<float>(rng.drawUniform(0.1, 1.5)));
      const auto  maxValue  = static_cast<float>(rng.drawUniform(0.0, 0.2));

      std::vector<IncrementalKDTree::Neighbor> near;
      index->radiusSearch(q, radiusSqr, near);
      const bool expected = std::any_of(
          near.begin(), near.end(), [&](const auto& n) { return values[n.index] <= maxValue; });

      ASSERT_EQUAL_(index->hasPointWithin(q, radiusSqr, values.data(), maxValue), expected);
      found += expected ? 1 : 0;
    }
    ASSERT_GT_(found, 200U);
    ASSERT_LT_(found, 1800U);
  }
}

// -------------------------------------------------------------------------
void test_options()
{
  using Options = IncrementalPointCloud::TCreationOptions;

  mrpt::config::CConfigFileMemory cfg;
  cfg.write("opts", "joint_pair_direction", false);
  cfg.write("opts", "new_surface_path", 0.5);
  cfg.write("opts", "pair_in_plane_weight", 0.25);
  Options opts;
  opts.loadFromConfigFile(cfg, "opts");
  ASSERT_(!opts.joint_pair_direction);
  ASSERT_EQUAL_(opts.new_surface_path, 0.5);
  ASSERT_EQUAL_(opts.pair_in_plane_weight, 0.25);

  mrpt::io::CMemoryStream buf;
  auto                    arch = mrpt::serialization::archiveFrom(buf);
  opts.writeToStream(arch);
  buf.Seek(0);
  Options loaded;
  loaded.readFromStream(arch);
  ASSERT_(!loaded.joint_pair_direction);
  ASSERT_EQUAL_(loaded.new_surface_path, 0.5);
  ASSERT_EQUAL_(loaded.pair_in_plane_weight, 0.25);

  // A map saved before these options existed gets their defaults:
  constexpr int8_t PREVIOUS_VERSION             = 6;
  *static_cast<int8_t*>(buf.getRawBufferData()) = PREVIOUS_VERSION;
  buf.Seek(0);
  loaded.readFromStream(arch);
  ASSERT_EQUAL_(loaded.joint_pair_direction, Options().joint_pair_direction);
  ASSERT_EQUAL_(loaded.new_surface_path, Options().new_surface_path);
  ASSERT_EQUAL_(loaded.pair_in_plane_weight, Options().pair_in_plane_weight);
  ASSERT_EQUAL_(loaded.index_voxel_size, opts.index_voxel_size);
}

}  // namespace

int main()
{
  try
  {
    rng.randomize(1234U);

    test_smallest_axis_and_disc_normal();
    test_turned_information();
    test_turned_information_in_plane_weight();
    test_turned_information_least_in_plane_weight();
    test_turned_information_tiny_lambda();
    test_joint_direction();
    test_in_plane_weight();
    test_joint_direction_against_brute_force();
    test_joint_direction_without_planes();
    test_new_surfaces(mola::PointIndexType::VoxelHash);
    test_new_surfaces(mola::PointIndexType::KDTree);
    test_age_of_points_is_kept();
    test_has_point_within();
    test_options();

    std::cout << "All tests passed.\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << mrpt::exception_to_str(e) << "\n";
    return 1;
  }
}
