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
 * @file   test_navstate_filter_defaults.cpp
 * @brief  Default implementations of the optional methods of NavStateFilter
 * @author Jose Luis Blanco Claraco
 * @date   Dec 26, 2026
 */

#include <mola_kernel/interfaces/NavStateFilter.h>
#include <mrpt/core/exceptions.h>

#include <iostream>
#include <optional>
#include <string>

namespace mola
{
/** An estimator written before estimated_twist() existed. */
class MockEstimator : public NavStateFilter
{
  DEFINE_MRPT_OBJECT(MockEstimator, mola)
 public:
  void initialize(const mrpt::containers::yaml&) override {}
  void spinOnce() override {}
  void reset() override {}
  void onNewObservation(const CObservation::ConstPtr&) override {}

  void fuse_pose(
      const mrpt::Clock::time_point&, const mrpt::poses::CPose3DPDFGaussian&,
      const std::string&) override
  {
  }
  void fuse_odometry(const mrpt::obs::CObservationOdometry&, const std::string&) override {}
  void fuse_imu(const mrpt::obs::CObservationIMU&) override {}
  void fuse_gnss(const mrpt::obs::CObservationGPS&) override {}
  void fuse_twist(
      const mrpt::Clock::time_point&, const mrpt::math::TTwist3D&,
      const mrpt::math::CMatrixDouble66&) override
  {
  }

  std::optional<NavState> estimated_navstate(
      const mrpt::Clock::time_point& timestamp, const std::string& frame_id) override
  {
    if (frame_id != "odom")
    {
      return {};
    }
    NavState s;
    s.twist = {mrpt::Clock::toDouble(timestamp), 2.0, 3.0, 4.0, 5.0, 6.0};
    return s;
  }
};
}  // namespace mola

IMPLEMENTS_MRPT_OBJECT(MockEstimator, NavStateFilter, mola)

namespace
{
void test_estimated_twist_default()
{
  mola::MockEstimator estimator;
  const auto          t = mrpt::Clock::fromDouble(10.0);

  const auto twist = estimator.estimated_twist(t, "odom");
  ASSERT_(twist.has_value());
  ASSERT_(*twist == estimator.estimated_navstate(t, "odom")->twist);
  ASSERT_NEAR_(twist->vx, 10.0, 1e-6);

  ASSERT_(!estimator.estimated_twist(t, "unknown").has_value());
}
}  // namespace

int main()
{
  try
  {
    test_estimated_twist_default();
    std::cout << "Test successful.\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << mrpt::exception_to_str(e) << "\n";
    return 1;
  }
}
