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
 * @file   test-search-scan-in-map.cpp
 * @brief  search_scan_in_map() on a synthetic room generated on the fly.
 */

#include <mola_relocalization/relocalization.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/math/wrap2pi.h>
#include <mrpt/poses/CPose3D.h>

#include <cmath>
#include <iostream>
#include <limits>

namespace
{
using mrpt::DEG2RAD;
using mrpt::math::TPose3D;

/// An L-shaped room of 20 x 12 m with its ground and two columns: it has no symmetries.
mrpt::maps::CSimplePointsMap make_room()
{
  mrpt::maps::CSimplePointsMap m;

  const auto wall = [&](double x0, double y0, double x1, double y1)
  {
    const double length = std::hypot(x1 - x0, y1 - y0);
    for (double s = 0; s <= length; s += 0.2)
    {
      for (double z = 0; z <= 3.0; z += 0.2)
      {
        const double k = s / length;
        m.insertPoint(
            static_cast<float>(x0 + k * (x1 - x0)), static_cast<float>(y0 + k * (y1 - y0)),
            static_cast<float>(z));
      }
    }
  };
  wall(-10, -6, 10, -6);
  wall(10, -6, 10, 2);
  wall(10, 2, 0, 2);
  wall(0, 2, 0, 6);
  wall(0, 6, -10, 6);
  wall(-10, 6, -10, -6);
  wall(4, -2, 4.4, -2);
  wall(-6, 1, -6, 1.4);

  for (double x = -10; x <= 10; x += 0.4)
  {
    for (double y = -6; y <= 6; y += 0.4)
    {
      m.insertPoint(static_cast<float>(x), static_cast<float>(y), 0.0f);
    }
  }
  return m;
}

mrpt::maps::CSimplePointsMap seen_from(const mrpt::maps::CSimplePointsMap& map, const TPose3D& pose)
{
  mrpt::maps::CSimplePointsMap scan;
  const mrpt::poses::CPose3D   p(pose);
  for (size_t i = 0; i < map.size(); i += 3)
  {
    mrpt::math::TPoint3Df g;
    map.getPointFast(i, g.x, g.y, g.z);
    const auto l = p.inverseComposePoint(mrpt::math::TPoint3D(g));
    scan.insertPoint(static_cast<float>(l.x), static_cast<float>(l.y), static_cast<float>(l.z));
  }
  return scan;
}

double yaw_distance(const TPose3D& a, const TPose3D& b)
{
  return std::abs(mrpt::math::wrapToPi(a.yaw - b.yaw));
}

void check_found(
    const TPose3D& truth, const TPose3D& center, const mola::ScanSearchParameters& params)
{
  const auto map   = make_room();
  const auto found = mola::search_scan_in_map({&map}, seen_from(map, truth), center, params);
  ASSERT_(!found.empty());

  // One and a half voxels, two in height (where the map is widened), and two steps in yaw:
  const auto& best = found.front();
  ASSERT_LT_(std::hypot(best.pose.x - truth.x, best.pose.y - truth.y), 0.75);
  ASSERT_LT_(std::abs(best.pose.z - truth.z), 1.0);
  ASSERT_LT_(yaw_distance(best.pose, truth), DEG2RAD(8.0));
  ASSERT_GT_(best.overlap, 0.8);
  ASSERT_LE_(best.overlap, 1.0);
  ASSERT_EQUAL_(best.pose.pitch, center.pitch);
  ASSERT_EQUAL_(best.pose.roll, center.roll);
}

void test_far_pose()
{
  mola::ScanSearchParameters params;
  params.half_xy  = 5.0;
  params.half_yaw = M_PI;
  check_found({3.0, -3.0, 1.0, DEG2RAD(110.0), 0, 0}, {-1.0, -1.0, 1.0, 0, 0, 0}, params);
}

void test_tilted_sensor()
{
  mola::ScanSearchParameters params;
  params.half_xy     = 4.0;
  params.half_yaw    = DEG2RAD(90.0);
  const double pitch = DEG2RAD(35.0);
  const double roll  = DEG2RAD(-20.0);
  check_found({2.0, -3.0, 1.2, DEG2RAD(60.0), pitch, roll}, {0, -2.0, 1.2, 0, pitch, roll}, params);
}

void test_height()
{
  mola::ScanSearchParameters params;
  params.half_xy  = 2.0;
  params.half_yaw = 0.5;
  params.half_z   = 2.0;
  check_found({1.0, -2.0, 2.4, 0.2, 0, 0}, {0, -2.0, 0.6, 0, 0, 0}, params);
}

// Far from the origin, and with a region larger than the map: the ends of the grids are used.
void test_ends_of_the_region()
{
  const auto    room = make_room();
  const TPose3D shift(5000.0, -3000.0, 40.0, 0, 0, 0);
  auto          map = room;
  map.changeCoordinatesReference(mrpt::poses::CPose3D(shift));
  const TPose3D truth(5003.0, -3003.0, 41.0, 0, 0, 0);

  mola::ScanSearchParameters params;
  params.half_yaw = 0.1;
  params.half_z   = 0.7;
  for (const double half_xy : {0.0, 3.2, 14.6})
  {
    params.half_xy = half_xy;
    for (const double k : {-1.0, 1.0})
    {
      auto center = truth;
      center.x += k * half_xy;
      center.y -= k * half_xy;
      const auto found = mola::search_scan_in_map(
          {&map}, seen_from(room, {3.0, -3.0, 1.0, 0, 0, 0}), center, params);
      ASSERT_(!found.empty());
      ASSERT_LT_((found[0].pose.translation() - truth.translation()).norm(), 1.3);
      ASSERT_GT_(found[0].overlap, 0.8);
    }
  }
}

void test_results_are_distinct_and_sorted()
{
  const auto map  = make_room();
  const auto scan = seen_from(map, {0, -2.0, 1.0, 0, 0, 0});

  mola::ScanSearchParameters params;
  params.half_xy  = 4.0;
  params.half_yaw = M_PI;
  for (const size_t max_results : {1, 8, 500})
  {
    params.max_results = max_results;
    const auto found   = mola::search_scan_in_map({&map}, scan, {0, -2.0, 1.0, 0, 0, 0}, params);
    ASSERT_LE_(found.size(), max_results);
    ASSERT_GE_(found.size(), std::min<size_t>(max_results, 8));
    for (size_t i = 0; i < found.size(); i++)
    {
      for (size_t j = i + 1; j < found.size(); j++)
      {
        ASSERT_GE_(found[i].score, found[j].score);
        ASSERT_EQUAL_(found[i].score, found[i].overlap);
        const auto& a = found[i].pose;
        const auto& b = found[j].pose;
        ASSERT_(
            std::hypot(a.x - b.x, a.y - b.y) >= params.min_distance ||
            yaw_distance(a, b) >= params.min_yaw_distance);
      }
    }
  }
}

// Two identical rooms: the expected position tells which one, but it does not hide a better place.
void test_expected_position()
{
  const auto room  = make_room();
  auto       other = room;
  other.changeCoordinatesReference(mrpt::poses::CPose3D::FromTranslation(24.0, 0, 0));
  const TPose3D truth(-2.0, -2.0, 1.0, 0, 0, 0);
  const auto    scan = seen_from(room, truth);

  mola::ScanSearchParameters params;
  params.half_xy        = 16.0;
  params.half_yaw       = 0.1;
  params.loss_per_meter = 0.01;
  const TPose3D center(10.0, -2.0, 1.0, 0, 0, 0);
  for (const double x : {-5.0, 25.0})
  {
    params.expected_position = mrpt::math::TPoint3D(x, -2.0, 1.0);
    const auto found         = mola::search_scan_in_map({&room, &other}, scan, center, params);
    ASSERT_(!found.empty());
    ASSERT_LT_(std::abs(found[0].pose.x - (x < 0 ? -2.0 : 22.0)), 0.75);
    ASSERT_LT_(found[0].score, found[0].overlap);
    ASSERT_GT_(found[0].score, 0.75);
  }

  // Only the first room:
  params.expected_position = mrpt::math::TPoint3D(25.0, -2.0, 1.0);
  const auto found         = mola::search_scan_in_map({&room}, scan, center, params);
  ASSERT_(!found.empty());
  ASSERT_LT_(std::abs(found[0].pose.x - truth.x), 0.75);
}

// The preference for the expected position counts even if it is worth less than one point.
void test_small_losses()
{
  mrpt::maps::CSimplePointsMap map;
  map.insertPoint(0.0f, 0.0f, 0.0f);
  map.insertPoint(1.0f, 0.0f, 0.0f);
  mrpt::maps::CSimplePointsMap scan;
  scan.insertPoint(0.0f, 0.0f, 0.0f);

  mola::ScanSearchParameters params;
  params.half_xy           = 1.0;
  params.half_yaw          = 0.0;
  params.max_results       = 1;
  params.expected_position = mrpt::math::TPoint3D(1.0, 0, 0);
  params.loss_per_meter    = 0.01;
  auto found               = mola::search_scan_in_map({&map}, scan, {0, 0, 0, 0, 0, 0}, params);
  ASSERT_EQUAL_(found.size(), 1U);
  ASSERT_NEAR_(found[0].pose.x, 1.0, 1e-9);
  ASSERT_NEAR_(found[0].score, 1.0, 1e-9);

  params.expected_position = mrpt::math::TPoint3D(-1.0, 0, 0);
  found                    = mola::search_scan_in_map({&map}, scan, {0, 0, 0, 0, 0, 0}, params);
  ASSERT_EQUAL_(found.size(), 1U);
  ASSERT_NEAR_(found[0].pose.x, 0.0, 1e-9);
  ASSERT_NEAR_(found[0].score, 0.99, 1e-9);
}

// With the same overlap at any yaw, the central one.
void test_ties_in_yaw()
{
  mrpt::maps::CSimplePointsMap map;
  map.insertPoint(0.0f, 0.0f, 0.0f);

  mola::ScanSearchParameters params;
  params.half_xy     = 1.0;
  params.max_results = 1;
  const auto found   = mola::search_scan_in_map({&map}, map, {0, 0, 0, 0.3, 0, 0}, params);
  ASSERT_EQUAL_(found.size(), 1U);
  ASSERT_NEAR_(found[0].pose.yaw, 0.3, 1e-9);
}

// Refused, instead of an overflow of the size of the grids.
void test_too_many_voxels()
{
  const auto map = make_room();

  const auto refused = [&](const mola::ScanSearchParameters& params)
  {
    try
    {
      mola::search_scan_in_map({&map}, map, {0, 0, 0, 0, 0, 0}, params);
    }
    catch (const std::exception&)
    {
      return true;
    }
    return false;
  };
  ASSERT_(!refused({}));

  mola::ScanSearchParameters small_voxels;
  small_voxels.voxel_size = 1e-9;
  ASSERT_(refused(small_voxels));

  const double inf = std::numeric_limits<double>::infinity();
  for (const double wrong : {-inf, -8.0, inf})
  {
    mola::ScanSearchParameters range;
    range.max_range = wrong;
    ASSERT_(refused(range));
    mola::ScanSearchParameters height;
    height.max_height = wrong;
    ASSERT_(refused(height));
  }
}

void test_map_in_layers_and_invalid_points()
{
  const auto    room = make_room();
  const TPose3D truth(1.0, -2.0, 1.0, 0.3, 0, 0);
  auto          scan = seen_from(room, truth);

  mola::ScanSearchParameters params;
  params.half_yaw  = 0.6;
  const auto whole = mola::search_scan_in_map({&room}, scan, {0, -2.0, 1.0, 0, 0, 0}, params);

  mrpt::maps::CSimplePointsMap a;
  mrpt::maps::CSimplePointsMap b;
  for (size_t i = 0; i < room.size(); i++)
  {
    mrpt::math::TPoint3Df p;
    room.getPointFast(i, p.x, p.y, p.z);
    (i % 2 ? a : b).insertPoint(p.x, p.y, p.z);
  }
  const float nan = std::numeric_limits<float>::quiet_NaN();
  a.insertPoint(nan, 0.0f, 0.0f);
  b.insertPoint(1e20f, 0.0f, 0.0f);
  const auto layers = mola::search_scan_in_map({&a, &b}, scan, {0, -2.0, 1.0, 0, 0, 0}, params);

  ASSERT_EQUAL_(whole.size(), layers.size());
  for (size_t i = 0; i < whole.size(); i++)
  {
    ASSERT_(whole[i].pose == layers[i].pose);
    ASSERT_EQUAL_(whole[i].overlap, layers[i].overlap);
  }

  // Nothing to look for:
  mrpt::maps::CSimplePointsMap empty;
  ASSERT_(mola::search_scan_in_map({&room}, empty, {}, params).empty());
  empty.insertPoint(nan, nan, nan);
  ASSERT_(mola::search_scan_in_map({&room}, empty, {}, params).empty());
}
}  // namespace

int main()
{
  try
  {
    test_far_pose();
    test_tilted_sensor();
    test_height();
    test_ends_of_the_region();
    test_results_are_distinct_and_sorted();
    test_expected_position();
    test_small_losses();
    test_ties_in_yaw();
    test_too_many_voxels();
    test_map_in_layers_and_invalid_points();
    std::cout << "Test successful." << std::endl;
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << e.what() << std::endl;
    return 1;
  }
}
