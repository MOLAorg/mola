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
 * @file   test_lidar_beam_correction.cpp
 * @brief  Unit tests for LidarBeamCorrection and its use in RawDataSourceBase
 * @author Jose Luis Blanco Claraco
 * @date   Dec 6, 2026
 */

#include <mola_kernel/interfaces/FilterBase.h>
#include <mola_kernel/interfaces/OfflineDatasetSource.h>
#include <mola_kernel/interfaces/RawDataConsumer.h>
#include <mola_kernel/interfaces/RawDataSourceBase.h>
#include <mola_kernel/utils/LidarBeamCorrection.h>
#include <mola_kernel/utils/OfflineReplay.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CSensoryFrame.h>

#include <cmath>
#include <cstdlib>  // setenv / unsetenv
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace mola
{
/** A data source that sends whatever the test gives it. */
class MockSource : public RawDataSourceBase
{
  DEFINE_MRPT_OBJECT(MockSource, mola)
 public:
  MockSource()           = default;
  ~MockSource() override = default;

  void spinOnce() override {}

  void send(const CObservation::Ptr& obs) { sendObservationsToFrontEnds(obs); }

  /** What a module with random access to its observations does on creation. */
  void create(const CObservation::Ptr& obs, const std::string& topic)
  {
    applyLidarBeamCorrection(obs, topic);
  }

 protected:
  void initialize_rds(const Yaml&) override {}
};

/** A dataset with random access to its entries, which never sends them. */
class MockDataset : public RawDataSourceBase, public OfflineDatasetSource
{
  DEFINE_MRPT_OBJECT(MockDataset, mola)
 public:
  MockDataset()           = default;
  ~MockDataset() override = default;

  void spinOnce() override {}

  size_t datasetSize() const override { return frames.size(); }

  mrpt::obs::CSensoryFrame::Ptr datasetGetObservations(size_t timestep) const override
  {
    return frames.at(timestep);
  }

  std::vector<mrpt::obs::CSensoryFrame::Ptr> frames;

 protected:
  void initialize_rds(const Yaml&) override {}
};

/** A filter whose output is a copy of its input, with the same label. */
class MockFilter : public FilterBase
{
  DEFINE_MRPT_OBJECT(MockFilter, mola)
 public:
  MockFilter()           = default;
  ~MockFilter() override = default;

  CObservation::Ptr doFilter(const CObservation::ConstPtr& o) override
  {
    const auto in = std::dynamic_pointer_cast<const mrpt::obs::CObservationPointCloud>(o);
    ASSERT_(in && in->pointcloud);
    auto out         = mrpt::obs::CObservationPointCloud::Create();
    out->sensorLabel = in->sensorLabel;
    out->pointcloud =
        std::dynamic_pointer_cast<mrpt::maps::CPointsMap>(in->pointcloud->duplicateGetSmartPtr());
    return out;
  }

  // Synchronous, so the test is deterministic:
  void onNewObservation(const CObservation::ConstPtr& o) override
  {
    sendObservationsToFrontEnds(doFilter(o));
  }
};
}  // namespace mola
IMPLEMENTS_MRPT_OBJECT(MockSource, mola::RawDataSourceBase, mola)
IMPLEMENTS_MRPT_OBJECT(MockDataset, mola::RawDataSourceBase, mola)
IMPLEMENTS_MRPT_OBJECT(MockFilter, mola::FilterBase, mola)

namespace
{
using mrpt::maps::CGenericPointsMap;
using mrpt::obs::CObservationPointCloud;

constexpr std::size_t NUM_RINGS       = 8;
constexpr std::size_t POINTS_PER_RING = 90;
constexpr std::size_t FIRST_REGULAR   = 6;  //!< index of the first regular point

enum class RingType
{
  None,
  UInt16,
  UInt8,
  Float
};

struct Consumer : mola::RawDataConsumer
{
  void onNewObservation(const mola::CObservation::ConstPtr& o) override { received.push_back(o); }

  std::vector<mola::CObservation::ConstPtr> received;
};

double elevationOfRing(std::size_t ring)
{
  return mrpt::DEG2RAD(-15.0 + 4.0 * static_cast<double>(ring));
}

mrpt::math::TPoint3D direction(double elevation, double azimuth)
{
  return {
      std::cos(elevation) * std::cos(azimuth), std::cos(elevation) * std::sin(azimuth),
      std::sin(elevation)};
}

/** A synthetic scan: a few special points that must never change, then
 *  NUM_RINGS x POINTS_PER_RING regular ones, each on the ray of its ring from
 *  a beam origin at radius `beamOrigin`. */
CGenericPointsMap::Ptr makeCloud(RingType ringType, double beamOrigin = 0)
{
  auto pc = CGenericPointsMap::Create();
  pc->registerField_float("intensity");
  switch (ringType)
  {
    case RingType::UInt16:
      pc->registerField_uint16("ring");
      break;
    case RingType::UInt8:
      pc->registerField_uint8("ring");
      break;
    case RingType::Float:
      pc->registerField_float("ring");
      break;
    case RingType::None:
      break;
  }

  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();

  // The last one is closer than 1 cm to its beam origin:
  const auto near = mrpt::math::TPoint3D(0, 0, 0.001) + (beamOrigin + 0.003) * direction(0, -0.5);

  std::vector<mrpt::math::TPoint3Df> pts = {
      {0.0F, 0.0F, 0.0F},
      {0.0F, 0.0F, 0.0F},
      {nan, 1.0F, 2.0F},
      {1.0F, inf, 2.0F},
      {1.0F, 2.0F, nan},
      {static_cast<float>(near.x), static_cast<float>(near.y), static_cast<float>(near.z)},
  };
  ASSERT_EQUAL_(pts.size(), FIRST_REGULAR);
  std::vector<std::size_t> rings(pts.size(), 1);

  for (std::size_t ring = 0; ring < NUM_RINGS; ring++)
  {
    for (std::size_t k = 0; k < POINTS_PER_RING; k++)
    {
      const double azimuth = mrpt::DEG2RAD(4.0 * static_cast<double>(k) - 179.0);
      const double range   = 2.0 + 0.7 * static_cast<double>(k) + 3.0 * static_cast<double>(ring);
      const auto   p       = mrpt::math::TPoint3D(beamOrigin * direction(0, azimuth)) +
                     range * direction(elevationOfRing(ring), azimuth);
      pts.emplace_back(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z));
      rings.push_back(ring);
    }
  }

  pc->resize(pts.size());
  for (std::size_t i = 0; i < pts.size(); i++)
  {
    pc->setPointFast(i, pts[i].x, pts[i].y, pts[i].z);
    pc->setPointField_float(i, "intensity", static_cast<float>(i));
    switch (ringType)
    {
      case RingType::UInt16:
        pc->setPointField_uint16(i, "ring", static_cast<uint16_t>(rings[i]));
        break;
      case RingType::UInt8:
        pc->setPointField_uint8(i, "ring", static_cast<uint8_t>(rings[i]));
        break;
      case RingType::Float:
        pc->setPointField_float(i, "ring", static_cast<float>(rings[i]));
        break;
      case RingType::None:
        break;
    }
  }
  return pc;
}

CObservationPointCloud::Ptr makeObservation(
    const std::string& label, RingType ringType = RingType::UInt16, double beamOrigin = 0)
{
  auto obs         = CObservationPointCloud::Create();
  obs->sensorLabel = label;
  obs->pointcloud  = makeCloud(ringType, beamOrigin);
  return obs;
}

CGenericPointsMap::Ptr cloneCloud(const mrpt::maps::CPointsMap::Ptr& pc)
{
  return std::dynamic_pointer_cast<CGenericPointsMap>(pc->duplicateGetSmartPtr());
}

template <typename T>
bool sameBytes(const mrpt::aligned_std_vector<T>& a, const mrpt::aligned_std_vector<T>& b)
{
  return a.size() == b.size() &&
         (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(T)) == 0);
}

/** True if point `i` has exactly the same x, y, z in both clouds. */
bool samePoint(const mrpt::maps::CPointsMap& a, const mrpt::maps::CPointsMap& b, std::size_t i)
{
  return std::memcmp(&a.getPointsBufferRef_x()[i], &b.getPointsBufferRef_x()[i], 4) == 0 &&
         std::memcmp(&a.getPointsBufferRef_y()[i], &b.getPointsBufferRef_y()[i], 4) == 0 &&
         std::memcmp(&a.getPointsBufferRef_z()[i], &b.getPointsBufferRef_z()[i], 4) == 0;
}

bool sameCoordinates(const mrpt::maps::CPointsMap& a, const mrpt::maps::CPointsMap& b)
{
  return sameBytes(a.getPointsBufferRef_x(), b.getPointsBufferRef_x()) &&
         sameBytes(a.getPointsBufferRef_y(), b.getPointsBufferRef_y()) &&
         sameBytes(a.getPointsBufferRef_z(), b.getPointsBufferRef_z());
}

/** True if all fields but x, y, z are the same in both clouds. */
bool sameOtherFields(const CGenericPointsMap& a, const CGenericPointsMap& b)
{
  if (a.float_fields().size() != b.float_fields().size())
  {
    return false;
  }
  for (const auto& [name, values] : a.float_fields())
  {
    if (!sameBytes(values, *b.getPointsBufferRef_float_field(name)))
    {
      return false;
    }
  }
  for (const auto& name : a.getPointFieldNames_uint16())
  {
    if (!sameBytes(
            *a.getPointsBufferRef_uint16_field(name), *b.getPointsBufferRef_uint16_field(name)))
    {
      return false;
    }
  }
  for (const auto& name : a.getPointFieldNames_uint8())
  {
    if (!sameBytes(
            *a.getPointsBufferRef_uint8_field(name), *b.getPointsBufferRef_uint8_field(name)))
    {
      return false;
    }
  }
  return true;
}

/** Checks that the regular points of `ring` are (`moved`) or are not on the
 *  rays of that ring raised by `dElevation`, with range and azimuth kept. */
void checkRing(
    const mrpt::maps::CPointsMap& corrected, const mrpt::maps::CPointsMap& original,
    std::size_t ring, double dElevation, bool moved, double beamOrigin = 0)
{
  for (std::size_t k = 0; k < POINTS_PER_RING; k++)
  {
    const std::size_t i = FIRST_REGULAR + ring * POINTS_PER_RING + k;
    if (!moved)
    {
      ASSERT_(samePoint(corrected, original, i));
      continue;
    }
    const double azimuth  = mrpt::DEG2RAD(4.0 * static_cast<double>(k) - 179.0);
    const double range    = 2.0 + 0.7 * static_cast<double>(k) + 3.0 * static_cast<double>(ring);
    const auto   expected = mrpt::math::TPoint3D(beamOrigin * direction(0, azimuth)) +
                          range * direction(elevationOfRing(ring) + dElevation, azimuth);
    mrpt::math::TPoint3D p;
    corrected.getPoint(i, p.x, p.y, p.z);
    // The inputs were rounded to float, and so is the result:
    ASSERT_LT_((p - expected).norm(), 2e-5 * (1.0 + range));
    ASSERT_(!samePoint(corrected, original, i));
  }
}

void checkSpecialPointsUntouched(
    const mrpt::maps::CPointsMap& corrected, const mrpt::maps::CPointsMap& original)
{
  for (std::size_t i = 0; i < FIRST_REGULAR; i++)
  {
    ASSERTMSG_(samePoint(corrected, original, i), mrpt::format("Special point %zu changed", i));
  }
  // In particular, null points are still null:
  for (std::size_t i = 0; i < 2; i++)
  {
    ASSERT_EQUAL_(corrected.getPointsBufferRef_x()[i], 0.0F);
    ASSERT_EQUAL_(corrected.getPointsBufferRef_y()[i], 0.0F);
    ASSERT_EQUAL_(corrected.getPointsBufferRef_z()[i], 0.0F);
  }
}

mola::Yaml yamlFromText(const std::string& text) { return mola::Yaml::FromText(text); }

bool throws(const std::function<void()>& f)
{
  try
  {
    f();
  }
  catch (const std::exception&)
  {
    return true;
  }
  return false;
}

// ---------------------------------------------------------------------------

void test_off_leaves_cloud_identical()
{
  mola::LidarBeamCorrection corr;
  ASSERT_(corr.empty());

  const auto obs      = makeObservation("lidar");
  const auto original = cloneCloud(obs->pointcloud);

  ASSERT_(!corr.apply(obs, "/lidar/points").has_value());
  ASSERT_(sameCoordinates(*obs->pointcloud, *original));
  ASSERT_(sameOtherFields(*cloneCloud(obs->pointcloud), *original));
}

void test_uniform_offset()
{
  constexpr double D_DEG = 0.75;

  for (const double beamOrigin : {0.0, 0.02})
  {
    mola::LidarBeamCorrection corr;
    corr.loadFromYaml(
        yamlFromText(
            mrpt::format("lidar: { d_elevation_deg: %f, beam_origin_m: %f }", D_DEG, beamOrigin)),
        "yaml");

    // No ring field is needed for a uniform correction:
    const auto obs      = makeObservation("lidar", RingType::None, beamOrigin);
    const auto original = cloneCloud(obs->pointcloud);

    const auto summary = corr.apply(obs);
    ASSERT_(summary.has_value());
    ASSERT_EQUAL_(
        *summary, mrpt::format(
                      "lidar_beam_correction: sensor='lidar' sensorLabel='lidar' "
                      "d_elevation_deg=0.75 beam_origin_m=%s (source: yaml)",
                      beamOrigin == 0 ? "0" : "0.02"));

    for (std::size_t ring = 0; ring < NUM_RINGS; ring++)
    {
      checkRing(*obs->pointcloud, *original, ring, mrpt::DEG2RAD(D_DEG), true, beamOrigin);
    }
    checkSpecialPointsUntouched(*obs->pointcloud, *original);
    ASSERT_(sameOtherFields(*cloneCloud(obs->pointcloud), *original));
  }
}

void test_per_ring_table_and_ring_types()
{
  // Rows for rings 1, 2 and 5 only; ring 20 does not exist in the clouds.
  const std::string table = "lidar: { d_elevation_deg: { 1: 0.5, 2: -0.25, 5: 1.0, 20: 3.0 } }";

  for (const auto ringType : {RingType::UInt16, RingType::UInt8, RingType::Float})
  {
    mola::LidarBeamCorrection corr;
    corr.loadFromYaml(yamlFromText(table), "yaml");

    const auto obs      = makeObservation("lidar", ringType);
    const auto original = cloneCloud(obs->pointcloud);

    const auto summary = corr.apply(obs);
    ASSERT_(summary.has_value());
    ASSERT_EQUAL_(
        *summary, std::string("lidar_beam_correction: sensor='lidar' sensorLabel='lidar' "
                              "d_elevation_deg={1: 0.5, 2: -0.25, 5: 1, 20: 3} beam_origin_m=0 "
                              "(source: yaml)"));

    for (std::size_t ring = 0; ring < NUM_RINGS; ring++)
    {
      double dDeg = 0;
      switch (ring)
      {
        case 1:
          dDeg = 0.5;
          break;
        case 2:
          dDeg = -0.25;
          break;
        case 5:
          dDeg = 1.0;
          break;
        default:
          break;
      }
      checkRing(*obs->pointcloud, *original, ring, mrpt::DEG2RAD(dDeg), dDeg != 0);
    }
    checkSpecialPointsUntouched(*obs->pointcloud, *original);
    ASSERT_(sameOtherFields(*cloneCloud(obs->pointcloud), *original));
  }

  // A table cannot be used without the ring of each point:
  mola::LidarBeamCorrection corr;
  corr.loadFromYaml(yamlFromText(table), "yaml");
  ASSERT_(throws([&]() { corr.apply(makeObservation("lidar", RingType::None)); }));
}

void test_float_rings_without_a_row()
{
  // Rows for rings 0 and 7: the table ends at ring 7.
  mola::LidarBeamCorrection corr;
  corr.loadFromYaml(yamlFromText("lidar: { d_elevation_deg: { 0: 0.5, 7: 0.5 } }"), "yaml");

  const auto obs = makeObservation("lidar", RingType::Float);
  auto&      pc  = dynamic_cast<CGenericPointsMap&>(*obs->pointcloud);

  // Values that are not a ring of the table, in points of ring 0:
  const std::vector<float> noRow = {
      -1.0F,
      -0.25F,
      -1e30F,
      std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::infinity(),
      -std::numeric_limits<float>::infinity(),
      7.75F,
      8.0F,
      1e30F,
  };
  for (std::size_t k = 0; k < noRow.size(); k++)
  {
    pc.setPointField_float(FIRST_REGULAR + k, "ring", noRow[k]);
  }
  // And values that round to a ring with a row:
  const std::vector<float> withRow = {0.25F, 6.75F, 7.25F};
  for (std::size_t k = 0; k < withRow.size(); k++)
  {
    pc.setPointField_float(FIRST_REGULAR + noRow.size() + k, "ring", withRow[k]);
  }
  const auto original = cloneCloud(obs->pointcloud);

  ASSERT_(corr.apply(obs).has_value());

  for (std::size_t k = 0; k < POINTS_PER_RING; k++)
  {
    const std::size_t i     = FIRST_REGULAR + k;
    const bool        moved = k >= noRow.size();
    ASSERTMSG_(
        samePoint(pc, *original, i) != moved,
        mrpt::format("Wrong handling of the ring value of point %zu", k));
  }
  checkRing(pc, *original, 1, 0.0, false);
  checkRing(pc, *original, 7, mrpt::DEG2RAD(0.5), true);
  checkSpecialPointsUntouched(pc, *original);
  ASSERT_(sameOtherFields(pc, *original));
}

void test_not_applied_twice()
{
  mola::LidarBeamCorrection corr;
  corr.loadFromYaml(yamlFromText("/lidar/points: { d_elevation_deg: 0.3 }"), "yaml");

  const auto obs      = makeObservation("lidar");
  const auto original = cloneCloud(obs->pointcloud);

  // Matched by the name of its stream, not by its label:
  ASSERT_(!corr.apply(obs).has_value());
  ASSERT_(sameCoordinates(*obs->pointcloud, *original));

  ASSERT_(corr.apply(obs, "/lidar/points").has_value());
  const auto once = cloneCloud(obs->pointcloud);
  ASSERT_(!sameCoordinates(*once, *original));

  // The same observation again, and another one sharing the same cloud:
  ASSERT_(!corr.apply(obs, "/lidar/points").has_value());
  auto sharing         = CObservationPointCloud::Create();
  sharing->sensorLabel = "lidar";
  sharing->pointcloud  = obs->pointcloud;
  ASSERT_(!corr.apply(sharing, "/lidar/points").has_value());
  ASSERT_(sameCoordinates(*obs->pointcloud, *once));

  // Many other clouds come and go; each one is corrected, and reported once:
  for (int i = 0; i < 300; i++)
  {
    const auto other = makeObservation("lidar");
    ASSERT_(!corr.apply(other, "/lidar/points").has_value());
    ASSERT_(sameCoordinates(*other->pointcloud, *once));
  }
  ASSERT_(!corr.apply(obs, "/lidar/points").has_value());
  ASSERT_(sameCoordinates(*obs->pointcloud, *once));
}

void test_two_sensors()
{
  // Two LiDARs in one source: each correction only reaches the sensor it
  // names, and a sensor that is not named is left untouched.
  mola::LidarBeamCorrection corr;
  corr.loadFromYaml(
      yamlFromText("/front/points: { d_elevation_deg: 0.4 }\nrear: { d_elevation_deg: -0.2 }"),
      "yaml");

  const auto front = makeObservation("front");
  const auto rear  = makeObservation("rear");
  const auto top   = makeObservation("top");
  const auto ref   = cloneCloud(front->pointcloud);

  ASSERT_(corr.apply(front, "/front/points").has_value());
  ASSERT_(corr.apply(rear, "/rear/points").has_value());
  ASSERT_(!corr.apply(top, "/top/points").has_value());

  for (std::size_t ring = 0; ring < NUM_RINGS; ring++)
  {
    checkRing(*front->pointcloud, *ref, ring, mrpt::DEG2RAD(0.4), true);
    checkRing(*rear->pointcloud, *ref, ring, mrpt::DEG2RAD(-0.2), true);
  }
  ASSERT_(sameCoordinates(*top->pointcloud, *ref));
  ASSERT_(sameOtherFields(*cloneCloud(top->pointcloud), *ref));

  // A sensor named in the configuration must provide point clouds:
  auto imu         = mrpt::obs::CObservationIMU::Create();
  imu->sensorLabel = "rear";
  ASSERT_(throws([&]() { corr.apply(imu); }));
  imu->sensorLabel = "imu";
  ASSERT_(!corr.apply(imu).has_value());
}

void test_invalid_configurations()
{
  for (const std::string text : {
           "lidar: { beam_origin_m: 0.01 }",
           "lidar: { d_elevation_deg: 0.1, d_azimuth_deg: 0.1 }",
           "lidar: { d_elevation_deg: { -1: 0.1 } }",
           "lidar: { d_elevation_deg: .nan }",
           "lidar: { d_elevation_deg: 90 }",
           "lidar: { d_elevation_deg: -90.0 }",
           "lidar: { d_elevation_deg: 135 }",
           "lidar: { d_elevation_deg: { 0: 0.1, 3: -90 } }",
           "lidar: { d_elevation_deg: { 0: 0.1, 3: 200 } }",
           "[1, 2]",
       })
  {
    mola::LidarBeamCorrection corr;
    ASSERTMSG_(
        throws([&]() { corr.loadFromYaml(yamlFromText(text), "yaml"); }), "Not rejected: " + text);
    ASSERT_(corr.empty());
  }

  // Just below the limit is accepted:
  mola::LidarBeamCorrection corr;
  ASSERT_(corr.empty());
  corr.loadFromYaml(yamlFromText("lidar: { d_elevation_deg: { 0: 89.9, 3: -89.9 } }"), "yaml");
  ASSERT_(!corr.empty());
}

/** The synthetic scan with all its regular points raised by `dDeg`. */
CGenericPointsMap::Ptr expectedCloud(double dDeg)
{
  auto                                        pc = makeCloud(RingType::UInt16);
  mola::LidarBeamCorrection::SensorCorrection c;
  c.d_elevation = mrpt::DEG2RAD(dDeg);
  ASSERT_EQUAL_(mola::LidarBeamCorrection::correctPointCloud(*pc, c), NUM_RINGS * POINTS_PER_RING);
  return pc;
}

/** One run of a data source with two consumers. Returns the logged lines. */
std::vector<std::string> runSource(
    const std::string& cfg, const CObservationPointCloud::Ptr& lidar,
    const CObservationPointCloud::Ptr& other)
{
  mola::MockSource         source;
  std::vector<std::string> log;
  source.logRegisterCallback([&log](
                                 std::string_view msg, const mrpt::system::VerbosityLevel,
                                 std::string_view, const mrpt::Clock::time_point)
                             { log.emplace_back(msg); });
  source.initialize(yamlFromText(cfg));

  Consumer c1;
  Consumer c2;
  source.attachToDataConsumer(c1);
  source.attachToDataConsumer(c2);

  // Offline access and live delivery of the same objects, twice:
  source.create(lidar, "/lidar/points");
  source.create(other, "/other/points");
  for (int i = 0; i < 2; i++)
  {
    source.send(lidar);
    source.send(other);
  }
  ASSERT_EQUAL_(c1.received.size(), 4U);
  ASSERT_EQUAL_(c2.received.size(), 4U);
  ASSERT_(c1.received.front() == lidar && c2.received.front() == lidar);
  return log;
}

void test_data_source()
{
  namespace fs              = std::filesystem;
  const char* const ENV_VAR = "MOLA_BEAM_CORRECTION_YAML";

  const fs::path file = fs::temp_directory_path() / "mola_test_lidar_beam_correction.yaml";
  {
    std::ofstream f(file);
    f << "/lidar/points:\n  d_elevation_deg: 0.6\n";
  }

  const auto        original = makeCloud(RingType::UInt16);
  const std::string prefix   = "lidar_beam_correction: sensor='/lidar/points' sensorLabel='lidar' ";

  // 1) Not configured, with the variable unset or empty: nothing changes and
  // nothing is logged.
  for (const bool emptyVariable : {false, true})
  {
    ::unsetenv(ENV_VAR);
    if (emptyVariable)
    {
      ::setenv(ENV_VAR, "", 1);
    }
    const auto lidar = makeObservation("lidar");
    const auto other = makeObservation("other");
    const auto log   = runSource("{}", lidar, other);
    ASSERT_(log.empty());
    ASSERT_(sameCoordinates(*lidar->pointcloud, *original));
    ASSERT_(sameCoordinates(*other->pointcloud, *original));
    ASSERT_(sameOtherFields(*cloneCloud(lidar->pointcloud), *original));
  }

  // 2) From the environment: corrected once, reported once, other sensors
  // untouched.
  {
    ::setenv(ENV_VAR, file.string().c_str(), 1);
    const auto lidar = makeObservation("lidar");
    const auto other = makeObservation("other");
    const auto log   = runSource("{}", lidar, other);
    ASSERT_EQUAL_(log.size(), 1U);
    ASSERT_EQUAL_(
        log.front(), prefix + "d_elevation_deg=0.6 beam_origin_m=0 (source: environment, file " +
                         file.string() + ")");
    ASSERT_(sameCoordinates(*lidar->pointcloud, *expectedCloud(0.6)));
    ASSERT_(sameCoordinates(*other->pointcloud, *original));
    ASSERT_(sameOtherFields(*cloneCloud(lidar->pointcloud), *original));
  }

  // 3) The parameters of the module take precedence over the environment:
  {
    const auto lidar = makeObservation("lidar");
    const auto other = makeObservation("other");
    const auto log   = runSource(
          "lidar_beam_correction:\n  /lidar/points:\n    d_elevation_deg: -0.1\n", lidar, other);
    ASSERT_EQUAL_(log.size(), 1U);
    ASSERT_EQUAL_(log.front(), prefix + "d_elevation_deg=-0.1 beam_origin_m=0 (source: yaml)");
    ASSERT_(sameCoordinates(*lidar->pointcloud, *expectedCloud(-0.1)));
    ASSERT_(sameCoordinates(*other->pointcloud, *original));
  }

  // 3b) Any of the two parameters, even empty, switches off the environment:
  for (const std::string cfg : {
           "lidar_beam_correction_file: ''",
           "lidar_beam_correction_file: ~",
           "lidar_beam_correction: {}",
           "lidar_beam_correction: ~",
       })
  {
    const auto lidar = makeObservation("lidar");
    const auto other = makeObservation("other");
    const auto log   = runSource(cfg, lidar, other);
    ASSERTMSG_(log.empty(), "Unexpected log with: " + cfg);
    ASSERTMSG_(sameCoordinates(*lidar->pointcloud, *original), "Corrected with: " + cfg);
    ASSERT_(sameCoordinates(*other->pointcloud, *original));
  }
  // An inline value that is neither a map nor null is still an error:
  for (const std::string cfg : {"lidar_beam_correction: 3", "lidar_beam_correction: [1, 2]"})
  {
    mola::MockSource source;
    ASSERTMSG_(throws([&]() { source.initialize(yamlFromText(cfg)); }), "Not rejected: " + cfg);
  }
  ::unsetenv(ENV_VAR);

  // 4) From a file named in the parameters, here matching by sensor label:
  {
    {
      std::ofstream f(file);
      f << "other:\n  d_elevation_deg: 0.2\n";
    }
    const auto lidar = makeObservation("lidar");
    const auto other = makeObservation("other");
    const auto log   = runSource("lidar_beam_correction_file: " + file.string(), lidar, other);
    ASSERT_EQUAL_(log.size(), 1U);
    ASSERT_EQUAL_(
        log.front(),
        "lidar_beam_correction: sensor='other' sensorLabel='other' "
        "d_elevation_deg=0.2 beam_origin_m=0 (source: file " +
            file.string() + ")");
    ASSERT_(sameCoordinates(*lidar->pointcloud, *original));
    ASSERT_(sameCoordinates(*other->pointcloud, *expectedCloud(0.2)));
  }

  // 5) Invalid: both parameters at once, and a file that does not exist.
  {
    mola::MockSource source;
    ASSERT_(throws(
        [&]()
        {
          source.initialize(yamlFromText(
              "lidar_beam_correction: { lidar: { d_elevation_deg: 0.1 } }\n"
              "lidar_beam_correction_file: " +
              file.string()));
        }));
  }
  {
    // Also with an empty path: it is the presence of both that counts.
    mola::MockSource source;
    ASSERT_(throws(
        [&]()
        {
          source.initialize(
              yamlFromText("lidar_beam_correction: { lidar: { d_elevation_deg: 0.1 } }\n"
                           "lidar_beam_correction_file: ''"));
        }));
  }
  fs::remove(file);
  {
    mola::MockSource source;
    ASSERT_(throws(
        [&]()
        { source.initialize(yamlFromText("lidar_beam_correction_file: " + file.string())); }));
  }
}

// mola::OfflineReplay hands the entries of a dataset to its consumers directly,
// not through sendObservationsToFrontEnds(): they are corrected all the same,
// and only once if the dataset is replayed again.
void test_offline_replay()
{
  const auto original = makeCloud(RingType::UInt16);

  auto ds = std::make_shared<mola::MockDataset>();
  ds->initialize(yamlFromText("lidar_beam_correction:\n  lidar:\n    d_elevation_deg: 0.6\n"));
  const auto lidar = makeObservation("lidar");
  const auto other = makeObservation("other");
  lidar->timestamp = mrpt::Clock::fromDouble(1.0);
  other->timestamp = mrpt::Clock::fromDouble(2.0);
  for (const auto& o : {lidar, other})
  {
    auto sf = mrpt::obs::CSensoryFrame::Create();
    sf->insert(o);
    ds->frames.push_back(sf);
  }

  for (int run = 0; run < 2; run++)
  {
    Consumer            consumer;
    mola::OfflineReplay replay;
    replay.add_source(ds, 0, ds->datasetSize());
    replay.add_consumer(&consumer);
    replay.run();
    ASSERT_EQUAL_(consumer.received.size(), 2U);
    ASSERT_(consumer.received.front() == lidar);
    ASSERT_(sameCoordinates(*lidar->pointcloud, *expectedCloud(0.6)));
    ASSERT_(sameCoordinates(*other->pointcloud, *original));
  }
}

void test_filters_never_correct()
{
  namespace fs              = std::filesystem;
  const char* const ENV_VAR = "MOLA_BEAM_CORRECTION_YAML";

  const fs::path file = fs::temp_directory_path() / "mola_test_lidar_beam_correction_filter.yaml";
  {
    std::ofstream f(file);
    f << "lidar:\n  d_elevation_deg: 0.6\n";
  }
  ::setenv(ENV_VAR, file.string().c_str(), 1);

  // source -> filter -> filter -> consumer, all of them seeing the variable:
  {
    mola::MockSource source;
    mola::MockFilter filter1;
    mola::MockFilter filter2;
    Consumer         consumer;
    source.initialize(yamlFromText("{}"));
    filter1.initialize(yamlFromText("{}"));
    filter2.initialize(yamlFromText("{}"));
    source.attachToDataConsumer(filter1);
    filter1.attachToDataConsumer(filter2);
    filter2.attachToDataConsumer(consumer);

    const auto lidar = makeObservation("lidar");
    source.send(lidar);

    ASSERT_EQUAL_(consumer.received.size(), 1U);
    const auto out = std::dynamic_pointer_cast<const CObservationPointCloud>(consumer.received[0]);
    ASSERT_(out && out != lidar && out->pointcloud != lidar->pointcloud);
    ASSERT_EQUAL_(out->sensorLabel, std::string("lidar"));
    // Corrected by the source, and only by it:
    ASSERT_(sameCoordinates(*lidar->pointcloud, *expectedCloud(0.6)));
    ASSERT_(sameCoordinates(*out->pointcloud, *expectedCloud(0.6)));
  }

  // A filter that gets data from elsewhere does not correct it either:
  {
    mola::MockFilter filter;
    Consumer         consumer;
    filter.initialize(yamlFromText("{}"));
    filter.attachToDataConsumer(consumer);
    filter.onNewObservation(makeObservation("lidar"));
    ASSERT_EQUAL_(consumer.received.size(), 1U);
    const auto out = std::dynamic_pointer_cast<const CObservationPointCloud>(consumer.received[0]);
    ASSERT_(out);
    ASSERT_(sameCoordinates(*out->pointcloud, *makeCloud(RingType::UInt16)));
  }
  ::unsetenv(ENV_VAR);

  // The parameters are not accepted in a filter, even empty:
  for (const std::string& cfg : {
           std::string("lidar_beam_correction: { lidar: { d_elevation_deg: 0.1 } }"),
           "lidar_beam_correction_file: " + file.string(),
           std::string("lidar_beam_correction_file: ''"),
       })
  {
    mola::MockFilter filter;
    std::string      error;
    try
    {
      filter.initialize(yamlFromText(cfg));
    }
    catch (const std::exception& e)
    {
      error = e.what();
    }
    ASSERTMSG_(
        error.find("define them in the data source") != std::string::npos,
        "Missing or wrong error with: " + cfg);
  }
  fs::remove(file);
}

void test_data_source_instances()
{
  ::unsetenv("MOLA_BEAM_CORRECTION_YAML");
  const auto original = makeCloud(RingType::UInt16);
  const auto config   = [](double dDeg)
  {
    return yamlFromText(
        mrpt::format("lidar_beam_correction: { lidar: { d_elevation_deg: %f } }", dDeg));
  };

  // The corrections of one data source do not reach another one:
  {
    mola::MockSource a;
    mola::MockSource b;
    mola::MockSource none;
    a.initialize(config(0.3));
    b.initialize(config(-0.5));
    none.initialize(yamlFromText("{}"));

    const auto obsA    = makeObservation("lidar");
    const auto obsB    = makeObservation("lidar");
    const auto obsNone = makeObservation("lidar");
    a.send(obsA);
    b.send(obsB);
    none.send(obsNone);
    ASSERT_(sameCoordinates(*obsA->pointcloud, *expectedCloud(0.3)));
    ASSERT_(sameCoordinates(*obsB->pointcloud, *expectedCloud(-0.5)));
    ASSERT_(sameCoordinates(*obsNone->pointcloud, *original));
  }

  // Initializing a source again without a correction removes the former one:
  {
    mola::MockSource source;
    source.initialize(config(0.3));
    const auto first = makeObservation("lidar");
    source.send(first);
    ASSERT_(sameCoordinates(*first->pointcloud, *expectedCloud(0.3)));

    source.initialize(yamlFromText("{}"));
    const auto second = makeObservation("lidar");
    source.send(second);
    ASSERT_(sameCoordinates(*second->pointcloud, *original));
  }

  // A source created where another one was destroyed starts with none:
  {
    std::optional<mola::MockSource> slot;
    slot.emplace();
    const mola::MockSource* const address = &*slot;
    slot->initialize(config(0.3));
    const auto first = makeObservation("lidar");
    slot->send(first);
    ASSERT_(sameCoordinates(*first->pointcloud, *expectedCloud(0.3)));

    slot.reset();
    slot.emplace();
    ASSERT_(address == &*slot);
    const auto beforeInitialize = makeObservation("lidar");
    slot->send(beforeInitialize);
    ASSERT_(sameCoordinates(*beforeInitialize->pointcloud, *original));

    slot->initialize(yamlFromText("{}"));
    const auto afterInitialize = makeObservation("lidar");
    slot->send(afterInitialize);
    ASSERT_(sameCoordinates(*afterInitialize->pointcloud, *original));
  }
}
}  // namespace

int main()
{
  try
  {
    test_off_leaves_cloud_identical();
    test_uniform_offset();
    test_per_ring_table_and_ring_types();
    test_float_rings_without_a_row();
    test_not_applied_twice();
    test_two_sensors();
    test_invalid_configurations();
    test_data_source();
    test_data_source_instances();
    test_offline_replay();
    test_filters_never_correct();
    std::cout << "All LidarBeamCorrection tests passed.\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << "Test failed: " << e.what() << "\n";
    return 1;
  }
}
