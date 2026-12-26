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
 * @file   test-mola_metric_maps_view_direction.cpp
 * @brief  ViewDirectionTest: the shortcut for similar views never changes the
 *         answer of the full test of the side of the surface.
 * @author Jose Luis Blanco Claraco
 * @date   Dec 26, 2026
 */

#include <mrpt/core/exceptions.h>

#include <Eigen/Dense>
#include <cmath>
#include <iostream>
#include <random>

#include "../src/view_direction_test.h"

namespace
{
using mola::ViewDirectionFilter;
using mola::internal::ViewDirectionTest;

class RandomGeometry
{
 public:
  Eigen::Vector3f unitVector()
  {
    Eigen::Vector3f v;
    do
    {
      v = {gaussian_(rng_), gaussian_(rng_), gaussian_(rng_)};
    } while (v.norm() < 1e-3f);
    return v.normalized();
  }

  float uniform(float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng_); }

  /// The covariance of a plane of normal `n`, or one without a clear normal.
  Eigen::Matrix3f covariance(const Eigen::Vector3f& n, bool isPlane)
  {
    const Eigen::Vector3f u = n.unitOrthogonal();
    const Eigen::Vector3f v = n.cross(u);
    const float           s = isPlane ? uniform(1e-4f, 0.05f) : uniform(0.2f, 1.0f);
    return s * n * n.transpose() + u * u.transpose() + uniform(0.6f, 1.0f) * v * v.transpose();
  }

  /// A view with a given component along the normal.
  Eigen::Vector3f view(const Eigen::Vector3f& n, float cosine, const Eigen::Vector3f& along)
  {
    return cosine * n + std::sqrt(1.0f - cosine * cosine) * along;
  }

 private:
  std::mt19937                    rng_{2026};
  std::normal_distribution<float> gaussian_;
};

struct Count
{
  int rejected = 0;
  int accepted = 0;
};

void check(
    const Eigen::Matrix3f& cov, const Eigen::Vector3f& v1, const Eigen::Vector3f& v2, Count& count)
{
  const ViewDirectionTest test(true, ViewDirectionFilter::SurfaceSide, 180.0);

  const bool expected = ViewDirectionTest::seenFromOppositeSides(cov, v1, v2, false);
  const bool result   = test.rejects(v1, v2, &cov, [] { return true; });
  ASSERTMSG_(
      expected == result, mrpt::format(
                              "v1=(%f,%f,%f) v2=(%f,%f,%f) dot=%f: expected %i", v1.x(), v1.y(),
                              v1.z(), v2.x(), v2.y(), v2.z(), v1.dot(v2), expected ? 1 : 0));
  (expected ? count.rejected : count.accepted)++;
}

// Any views, any surface:
void test_random()
{
  RandomGeometry g;
  Count          count;
  for (int i = 0; i < 300000; i++)
  {
    const auto n = g.unitVector();
    check(g.covariance(n, i % 4 != 0), g.unitVector(), g.unitVector(), count);
  }
  ASSERT_GT_(count.rejected, 10000);
  ASSERT_GT_(count.accepted, 10000);
}

// The most similar views that are still on opposite sides: both with the least
// component along the normal, and the rest of them almost in one direction.
void test_near_the_limit()
{
  constexpr float MIN_ABS_COS = 0.25f;

  RandomGeometry g;
  Count          count;
  for (int i = 0; i < 300000; i++)
  {
    const Eigen::Vector3f n  = g.unitVector();
    const Eigen::Vector3f u  = n.unitOrthogonal();
    const Eigen::Vector3f w  = n.cross(u);
    const float           a  = g.uniform(0.0f, 6.28f);
    const float           da = g.uniform(-0.05f, 0.05f);
    const auto            v1 =
        g.view(n, MIN_ABS_COS + g.uniform(-0.01f, 0.01f), std::cos(a) * u + std::sin(a) * w);
    const auto v2 = g.view(
        n, -MIN_ABS_COS + g.uniform(-0.01f, 0.01f), std::cos(a + da) * u + std::sin(a + da) * w);

    // Vectors read from a file may be a bit away from the unit norm:
    const float scale = g.uniform(0.98f, 1.02f);
    check(g.covariance(n, true), v1, v2, count);
    check(g.covariance(n, true), scale * v1, scale * v2, count);
  }
  ASSERT_GT_(count.rejected, 10000);
  ASSERT_GT_(count.accepted, 10000);
}
}  // namespace

int main()
{
  try
  {
    test_random();
    test_near_the_limit();
    std::cout << "Test successful." << std::endl;
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << e.what() << std::endl;
    return 1;
  }
}
