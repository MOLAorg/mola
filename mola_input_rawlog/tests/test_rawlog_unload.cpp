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
 * @file   test_rawlog_unload.cpp
 * @brief  Random access to a rawlog unloads old observations, but never those
 *         of the last entries read, however many observations they hold, nor
 *         those of an entry read again.
 */

#include <mola_input_rawlog/RawlogDataset.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/core/format.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CRawlog.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/system/filesystem.h>

#include <iostream>
#include <memory>
#include <string>

namespace
{
mrpt::Clock::time_point stamp_of(double t) { return mrpt::Clock::fromDouble(1e9 + t); }

constexpr size_t NUM_SMALL_ENTRIES = 100;

// Rawlog: a point cloud in an external file, then two entries with more
// observations each than the unload limit, then small entries.
std::string write_test_rawlog(const std::string& dir)
{
  mrpt::obs::CRawlog rawlog;

  auto pc         = mrpt::obs::CObservationPointCloud::Create();
  pc->timestamp   = stamp_of(0);
  pc->sensorLabel = "lidar";
  auto pts        = mrpt::maps::CSimplePointsMap::Create();
  pts->insertPoint(1, 2, 3);
  pts->insertPoint(4, 5, 6);
  pc->pointcloud = pts;
  pc->setAsExternalStorage(
      dir + "/cloud.bin",
      mrpt::obs::CObservationPointCloud::ExternalStorageFormat::MRPT_Serialization);
  pc->unload();  // writes the external file
  ASSERT_(!pc->pointcloud);

  auto sf0 = mrpt::obs::CSensoryFrame::Create();
  sf0->insert(pc);
  rawlog.insert(sf0);

  double     t           = 0.001;
  const auto addImuEntry = [&](size_t n)
  {
    auto sf = mrpt::obs::CSensoryFrame::Create();
    for (size_t i = 0; i < n; i++)
    {
      auto imu       = mrpt::obs::CObservationIMU::Create();
      imu->timestamp = stamp_of(t);
      t += 0.001;
      sf->insert(imu);
    }
    rawlog.insert(sf);
  };
  addImuEntry(600);
  addImuEntry(600);
  for (size_t i = 0; i < NUM_SMALL_ENTRIES; i++)
  {
    addImuEntry(1);
  }

  const auto file = dir + "/test.rawlog";
  ASSERT_(rawlog.saveToRawLogFile(file));
  return file;
}

std::shared_ptr<mola::RawlogDataset> open_dataset(const std::string& file)
{
  auto ds = std::make_shared<mola::RawlogDataset>();
  ds->setMinLoggingLevel(mrpt::system::LVL_WARN);
  ds->initialize(mola::Yaml::FromText(
      mrpt::format("params:\n  rawlog_filename: '%s'\n  read_all_first: true\n", file.c_str())));
  ASSERT_EQUAL_(ds->datasetSize(), 3 + NUM_SMALL_ENTRIES);
  return ds;
}

mrpt::obs::CObservationPointCloud::Ptr loaded_cloud(const mola::RawlogDataset& ds)
{
  const auto pc =
      ds.datasetGetObservations(0)->getObservationByClass<mrpt::obs::CObservationPointCloud>();
  ASSERT_(pc);
  pc->load();
  ASSERT_(pc->pointcloud);
  return pc;
}

// Removes the test files, also on failure.
struct TempFiles
{
  const std::string base = mrpt::system::getTempFileName();
  const std::string dir  = base + "_rawlog_unload";

  ~TempFiles()
  {
    mrpt::system::deleteFilesInDirectory(dir, true);
    mrpt::system::deleteFile(base);
  }
};
}  // namespace

int main()
{
  try
  {
    const TempFiles tmp;
    ASSERT_(mrpt::system::createDirectory(tmp.dir));
    const auto file = write_test_rawlog(tmp.dir);

    const auto ds = open_dataset(file);
    const auto pc = loaded_cloud(*ds);

    // Over 1000 more observations, in two entries: the cloud stays loaded.
    ds->datasetGetObservations(1);
    ds->datasetGetObservations(2);
    ASSERT_(pc->pointcloud);

    // Once it is old enough, it is unloaded, so memory stays bounded:
    for (size_t i = 3; i < ds->datasetSize(); i++)
    {
      ds->datasetGetObservations(i);
    }
    ASSERT_(!pc->pointcloud);

    // An entry read again counts as just read: after the 64 entries that are
    // always kept loaded, reading the first one again keeps its cloud.
    const auto ds2 = open_dataset(file);
    const auto pc2 = loaded_cloud(*ds2);
    for (size_t i = 1; i < 64; i++)
    {
      ds2->datasetGetObservations(i);
    }
    ds2->datasetGetObservations(0);
    ASSERT_(pc2->pointcloud);

    std::cout << "All tests passed.\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << mrpt::exception_to_str(e) << "\n";
    return 1;
  }
}
