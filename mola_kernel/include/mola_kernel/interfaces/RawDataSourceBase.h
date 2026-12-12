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
 * @file   RawDataSourceBase.h
 * @brief  Virtual interface for data sources, either real sensors or datasets
 * @author Jose Luis Blanco Claraco
 * @date   Nov 21, 2018
 */
#pragma once

#include <mola_kernel/Yaml.h>
#include <mola_kernel/interfaces/ExecutableBase.h>
#include <mola_kernel/interfaces/RawDataConsumer.h>
#include <mrpt/core/WorkerThreadsPool.h>
#include <mrpt/core/initializer.h>
#include <mrpt/core/pimpl.h>
#include <mrpt/io/CCompressedOutputStream.h>
#include <mrpt/obs/CObservation.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/version.h>  // MRPT_VERSION

#include <mutex>
#include <string>

/** Feature macro: when defined, RawDataSourceBase offers
 *  applyLidarBeamCorrection() and the `lidar_beam_correction` parameters.
 *  Lets out-of-repo modules detect the feature at compile time. */
#define MOLA_KERNEL_RDS_HAS_LIDAR_BEAM_CORRECTION 1

namespace mola
{
/** 0-based indices of observations in a dataset */
using timestep_t = std::size_t;

/** Virtual base for raw-observation data sources (sensors, dataset
 * parsers,...) \ingroup mola_kernel_interfaces_grp */
class RawDataSourceBase : public mola::ExecutableBase
{
  DEFINE_VIRTUAL_MRPT_OBJECT(RawDataSourceBase, mola)

 public:
  RawDataSourceBase();
  virtual ~RawDataSourceBase();

  // Delete copy constructor and copy assignment operator
  RawDataSourceBase(const RawDataSourceBase&)            = delete;
  RawDataSourceBase& operator=(const RawDataSourceBase&) = delete;

  // Delete move constructor and move assignment operator
  RawDataSourceBase(RawDataSourceBase&&)            = delete;
  RawDataSourceBase& operator=(RawDataSourceBase&&) = delete;

  /** Attach this object to a consumer. A shared_ptr is created to keep a
   * reference to the object. */
  void attachToDataConsumer(RawDataConsumer& rdc);

  /** Loads common parameters for all RDS.
   * This handles:
   * - `gui_preview_sensors`: Enable displaying sensor data in a subwindow.
   * - `export_to_rawlog`: If defined, save observations to the given rawlog
   * file.
   * - `force_load_lazy_load`: (Default=false) Force load() on all incoming
   * observations.
   * - `quit_mola_app_on_dataset_end`: (Default=false) Quits the MOLA app when
   * end of dataset is reached.
   * - `lidar_beam_correction`: (Default=none) Corrections of the elevation of
   * the LiDAR beams of selected sensors, applied to their point clouds before
   * any consumer sees them: a map with one entry per sensor label or topic,
   * see mola::LidarBeamCorrection. A null value or an empty map means no
   * correction.
   * - `lidar_beam_correction_file`: (Default=none) Path to a YAML file with
   * such a map, as an alternative to the former (giving both is an error). An
   * empty path means no correction.
   *
   * If none of the last two is present, the environment variable
   * `MOLA_BEAM_CORRECTION_YAML` (unset or empty: no correction) is taken as
   * `lidar_beam_correction_file`, which allows enabling the correction in
   * applications that build this module configuration internally. If any of
   * them is present, even with an empty value, the environment is not used.
   *
   * Filters (mola::FilterBase) never apply this correction, since their input
   * was already corrected by its data source: they ignore the environment
   * variable, and giving them any of the two parameters is an error.
   *
   * For each corrected sensor, one line is logged with its first corrected
   * cloud: `lidar_beam_correction: sensor='<key>' sensorLabel='<label>'
   * d_elevation_deg=<value|{ring: value, ...}> beam_origin_m=<value> (source:
   * yaml|file <path>|environment, file <path>)`. Nothing is logged if there
   * is no correction.
   */
  void initialize(const Yaml& cfg) override final;

  /** @name Offline replay (see mola::OfflineReplay)
   *  Used by `mola-cli` in offline replay mode, which then never calls
   *  spinOnce() on dataset sources: the replay driver reads the entries
   *  (mola::OfflineDatasetSource) and hands each one to its source here.
   *  @{ */

  /** Sends the observations of one dataset entry to the attached consumers,
   *  in order, exactly as during timed playback, but at the caller's pace. */
  void sendOfflineEntryToFrontEnds(const mrpt::obs::CSensoryFrame::Ptr& sf);

  /** The replay of this dataset is over: same effect as reaching its end
   *  during timed playback (e.g. quitting, with `quit_mola_app_on_dataset_end`). */
  void notifyOfflineReplayEnded();
  /** @} */

 protected:
  /** Loads children specific parameters */
  virtual void initialize_rds(const Yaml& cfg) = 0;

 public:
  /** Applies the LiDAR beam correction of the common parameters, if one is
   * defined for `topic` (if given) or for the sensor label of `obs`. Does
   * nothing otherwise, if the cloud is not loaded, or if this point cloud was
   * already corrected.
   *
   * It is called for every observation sent with
   * sendObservationsToFrontEnds(), and by mola::OfflineReplay for every
   * observation it reads, once loaded. Modules that also hand out
   * observations by other means (e.g. mola::OfflineDatasetSource) should call
   * it on each observation they create, so all consumers get corrected
   * clouds; those that read named streams (e.g. ROS topics) should pass the
   * name too, so a correction can be defined for a topic, whatever its sensor
   * label is.
   */
  void applyLidarBeamCorrection(const CObservation::Ptr& obs, const std::string& topic = {}) const;

 protected:
  /** Send an observation to the associated target front-ends */
  void sendObservationsToFrontEnds(const CObservation::Ptr& obs);

  /** Make sure the observation is loaded in memory (for externally-stored
   * classes), etc. Only has effect if the option `force_load_lazy_load` was
   * set to `true` */
  virtual void prepareObservationBeforeFrontEnds(const CObservation::Ptr& obs) const;

  /** Should be called by derived classes if the end of a dataset was reached
   * during spin()  */
  void onDatasetPlaybackEnds();

 private:
  /** Target of captured data */
  std::vector<RawDataConsumer*> rdc_;

  /** Protects rdc_: modules are initialized in PARALLEL threads by
   * mola_launcher, so two consumers attaching to the same data source race on
   * this vector.
   */
  mutable std::mutex rdc_mtx_;

  /** used to optionally export captured observations to an MRPT rawlog */
  mrpt::io::CCompressedOutputStream export_to_rawlog_out_;

  mrpt::WorkerThreadsPool worker_pool_export_rawlog_{
      1, mrpt::WorkerThreadsPool::POLICY_FIFO, "worker_pool_export_rawlog"};

  mrpt::WorkerThreadsPool gui_updater_threadpool_{
      1 /* 1 thread */, mrpt::WorkerThreadsPool::POLICY_FIFO, "gui_updater_threadpool"};

  struct SensorViewerImpl;
  /** Optional real-time GUI view of sensor data. Viewers indexed by
   * sensor_label */
  std::map<std::string, mrpt::pimpl<SensorViewerImpl>> sensor_preview_gui_;

  bool force_load_lazy_load_         = false;
  bool quit_mola_app_on_dataset_end_ = false;
};

}  // namespace mola
