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
 * @file   RawDataSourceBase.cpp
 * @brief  Virtual interface for data sources, either real sensors or datasets
 * @author Jose Luis Blanco Claraco
 * @date   Nov 21, 2018
 */

#include <mola_kernel/GuiWidgetDescription.h>
#include <mola_kernel/interfaces/FilterBase.h>
#include <mola_kernel/interfaces/RawDataSourceBase.h>
#include <mola_kernel/interfaces/VizInterface.h>
#include <mola_kernel/utils/LidarBeamCorrection.h>
#include <mola_yaml/yaml_helpers.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/core/get_env.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservationVelodyneScan.h>
#include <mrpt/serialization/CArchive.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>

using namespace mola;

// arguments: class_name, parent_class, class namespace
IMPLEMENTS_VIRTUAL_MRPT_OBJECT(RawDataSourceBase, ExecutableBase, mola)

struct RawDataSourceBase::SensorViewerImpl
{
  unsigned int           decimation{1}, decimation_counter{0};
  std::string            sensor_label;
  std::string            win_pos;  //!< "[x,y,width,height]"
  mrpt::containers::yaml extra_parameters;

  bool gui_created = false;
};

namespace
{
/** The optional LiDAR beam corrections of each data source. They are kept
 * here, and not in a data member, so the layout of the class does not change.
 */
struct BeamCorrections
{
  std::mutex                                                               mtx;
  std::map<const RawDataSourceBase*, std::shared_ptr<LidarBeamCorrection>> bySource;

  /** Size of `bySource`, to skip the lock while no source has corrections. */
  std::atomic<std::size_t> count{0};
};

BeamCorrections& beamCorrections()
{
  // Never destroyed: data sources may be destroyed at any point of the
  // program exit.
  static BeamCorrections& instance = *new BeamCorrections();
  return instance;
}

/** Sets (or removes, if null) the corrections of one data source. */
void setBeamCorrections(
    const RawDataSourceBase* source, const std::shared_ptr<LidarBeamCorrection>& corrections)
{
  auto&                             all = beamCorrections();
  const std::lock_guard<std::mutex> lck(all.mtx);
  if (corrections)
  {
    all.bySource[source] = corrections;
  }
  else
  {
    all.bySource.erase(source);
  }
  all.count = all.bySource.size();
}
}  // namespace

RawDataSourceBase::RawDataSourceBase() = default;

RawDataSourceBase::~RawDataSourceBase()
{
  if (beamCorrections().count != 0)
  {
    setBeamCorrections(this, {});
  }
  if (gui_updater_threadpool_.pendingTasks() > 0)
  {
    MRPT_LOG_INFO_STREAM(
        "Dtor called while gui_updater_threadpool_ still has "
        << gui_updater_threadpool_.pendingTasks() << " tasks. Aborting them.");
    gui_updater_threadpool_.clear();
  }
  while (worker_pool_export_rawlog_.pendingTasks() > 0)
  {
    MRPT_LOG_THROTTLE_INFO_STREAM(
        1.0, "Dtor called while worker_pool_export_rawlog_ still has "
                 << worker_pool_export_rawlog_.pendingTasks() << " tasks. Waiting for them...");
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}

void RawDataSourceBase::initialize(const Yaml& cfg)
{
  MRPT_TRY_START

  // Handle optional sensor preview GUI:
  if (cfg.has("gui_preview_sensors"))
  {
    auto ds_preview = cfg["gui_preview_sensors"];
    for (const auto& s : ds_preview.asSequence())
    {
      auto       sensor     = mrpt::containers::yaml(s);
      const auto label      = sensor["raw_sensor_label"].as<std::string>();
      const auto decimation = sensor.getOrDefault<unsigned int>("decimation", 1);
      const auto win_pos    = sensor.getOrDefault<std::string>("win_pos", "");

      // store here to help computing sensor rate in the GUI
      sensor["sensor_rate_decimation"] = decimation;

      // Allow quickly disabling sections:
      if (!sensor.getOrDefault("enabled", true))
      {
        continue;
      }

      ASSERTMSG_(
          sensor_preview_gui_.find(label) == sensor_preview_gui_.end(),
          mrpt::format("Duplicated sensor label in `gui_preview_sensors`: `%s`", label.c_str()));
      auto& sv = sensor_preview_gui_[label] =
          mrpt::make_impl<RawDataSourceBase::SensorViewerImpl>();

      sv->decimation       = decimation;
      sv->sensor_label     = label;
      sv->win_pos          = win_pos;
      sv->extra_parameters = sensor;
      // sv->win: Create a window when the sensor actually publishes.
    }
  }

  // Handle optional export to rawlog file
  if (auto fil = cfg.getOrDefault<std::string>("export_to_rawlog", ""); !fil.empty())
  {
    MRPT_LOG_INFO_STREAM("Exporting to rawlog file: " << fil);
    if (!export_to_rawlog_out_.open(fil))
    {
      THROW_EXCEPTION_FMT("Error opening for write: `%s`", fil.c_str());
    }
  }

  // Optional force load lazy-load observations:
  YAML_LOAD_MEMBER_OPT(force_load_lazy_load, bool);
  YAML_LOAD_MEMBER_OPT(quit_mola_app_on_dataset_end, bool);

  // Optional LiDAR beam correction. If any of its two parameters is present,
  // even if empty, it takes precedence over the environment variable, which
  // allows enabling it in applications that build this configuration
  // internally.
  {
    // Always start from no corrections, whatever is left from a former
    // initialization:
    setBeamCorrections(this, {});

    const bool hasInline = cfg.has("lidar_beam_correction");
    const bool hasFile   = cfg.has("lidar_beam_correction_file");
    ASSERTMSG_(
        !hasInline || !hasFile,
        "Only one of 'lidar_beam_correction' and 'lidar_beam_correction_file' can be given");

    // Filters forward data that its source already corrected:
    const bool isFilter = dynamic_cast<const FilterBase*>(this) != nullptr;
    ASSERTMSG_(
        !isFilter || (!hasInline && !hasFile),
        "'lidar_beam_correction' and 'lidar_beam_correction_file' are not parameters of filters: "
        "define them in the data source instead");

    std::shared_ptr<LidarBeamCorrection> corrections;
    if (hasInline)
    {
      // A null value: no correction, not even from the environment.
      const auto inlineMap = cfg["lidar_beam_correction"];
      if (!inlineMap.isNullNode())
      {
        corrections = std::make_shared<LidarBeamCorrection>();
        corrections->loadFromYaml(inlineMap, "yaml");
      }
    }
    else if (!isFilter)
    {
      std::string file;
      std::string source = "file ";
      if (hasFile)
      {
        // An empty path: no correction, not even from the environment.
        const auto path = cfg["lidar_beam_correction_file"];
        if (!path.isNullNode())
        {
          file = path.as<std::string>();
        }
      }
      else
      {
        file   = mrpt::get_env<std::string>("MOLA_BEAM_CORRECTION_YAML");
        source = "environment, file ";
      }
      if (!file.empty())
      {
        corrections = std::make_shared<LidarBeamCorrection>();
        corrections->loadFromYaml(mrpt::containers::yaml::FromFile(file), source + file);
      }
    }
    if (corrections)
    {
      setBeamCorrections(this, corrections);
    }
  }

  // children params:
  this->initialize_rds(cfg);

  MRPT_TRY_END
}

void RawDataSourceBase::sendObservationsToFrontEnds(const mrpt::obs::CObservation::Ptr& obs)
{
  MRPT_TRY_START

  ASSERT_(obs);

  // Before any consumer, the rawlog export or the GUI see it:
  applyLidarBeamCorrection(obs);

  // Snapshot the consumer list under the lock (it may still be growing if
  // another module is initializing concurrently), then dispatch without holding
  // the lock so onNewObservation() is not serialized.
  std::vector<RawDataConsumer*> consumers;
  {
    std::lock_guard<std::mutex> lck(rdc_mtx_);
    consumers = rdc_;
  }
  // Forward the data to my associated consumer:
  if (!consumers.empty())
  {
    // prepare observation before processing it:
    prepareObservationBeforeFrontEnds(obs);

    // Forward data:
    for (auto& subscriber : consumers)
    {
      subscriber->onNewObservation(obs);
    }
  }
  else
  {
    // double POD zero initialized by default:
    thread_local std::map<std::string, double> lastWarnPerLabel;

    double&      lastWarn = lastWarnPerLabel[obs->sensorLabel];
    const double now      = mrpt::Clock::nowDouble();
    if (now - lastWarn >= 10.0)
    {
      lastWarn = now;
      MRPT_LOG_WARN_FMT(
          "[sendObservationsToFrontEnds] Dropping observation '%s': no "
          "consumer is attached.",
          obs->sensorLabel.c_str());
    }
  }

  // if we are storing data to .rawlog, enqueue it in the specific worker
  // thread:
  if (export_to_rawlog_out_.is_open())
  {
    try
    {
      auto fut = worker_pool_export_rawlog_.enqueue(
          // NOLINTNEXTLINE(performance-unnecessary-value-param) on purpose
          [this](mrpt::obs::CObservation::Ptr o)
          {
            if (!o)
            {
              return;
            }
            auto a = mrpt::serialization::archiveFrom(this->export_to_rawlog_out_);
            a << o;
          },
          obs);

      (void)fut;
    }
    catch (const std::runtime_error&)
    {
      // Pool already stopped (app shutting down): drop this task.
    }
  }

  // Send this observation for GUI preview, if enabled:
  const auto it_sen_gui = sensor_preview_gui_.find(obs->sensorLabel);
  if (it_sen_gui != sensor_preview_gui_.end())
  {
    // A launch YAML can request a sensor preview (`gui_preview_sensors`)
    // independently of whether a `viz` module is actually instantiated
    // (e.g. MOLA_WITH_GUI=false with a launch file that forgot to gate
    // that section too). That is a legitimate headless configuration, not
    // an error, so check once here rather than enqueueing a task that is
    // certain to throw-and-catch on every single observation -- which
    // otherwise floods the log at ERROR level for the whole run.
    if (this->findService<mola::VizInterface>().empty())
    {
      MRPT_LOG_THROTTLE_WARN_STREAM(
          10.0, "GUI preview requested for sensor '"
                    << obs->sensorLabel
                    << "' but no MolaViz module is running -- skipping preview "
                       "(set MOLA_WITH_GUI=true, or drop this sensor from "
                       "'gui_preview_sensors' for headless runs).");
    }
    else
    {
      // Create and enqueue the GUI update function, as a lambda:
      RawDataSourceBase::SensorViewerImpl* sv = &(*it_sen_gui->second);

      auto func = [this, sv, obs]()
      {
        try
        {
          ProfilerEntry pe(profiler_, "send to viz lambda");

          using namespace mrpt::viz;

          // GUI update decimation:
          if (++sv->decimation_counter < sv->decimation)
          {
            return;
          }
          sv->decimation_counter = 0;

          // Create subwindow now. The availability check above only covers
          // the common case; still guard here in case the module went away
          // between enqueueing and running (e.g. app shutdown race).
          auto vizMods = this->findService<mola::VizInterface>();
          ASSERTMSG_(!vizMods.empty(), "Could not find a running MolaViz module");
          auto viz = std::dynamic_pointer_cast<VizInterface>(vizMods.at(0));

          // Create GUI upon first call:
          if (!sv->gui_created)
          {
            mola::gui::WindowDescription desc;
            desc.title = sv->sensor_label;

            // Apply user-provided position/size if available.
            // Documented format: "[x,y,width,height]" (brackets and commas).
            if (!sv->win_pos.empty())
            {
              // Normalize: remove brackets, replace commas with spaces.
              std::string cleaned = sv->win_pos;
              for (char& c : cleaned)
              {
                if (c == '[' || c == ']' || c == ',')
                {
                  c = ' ';
                }
              }

              int x = 0;
              int y = 0;
              int w = 0;
              int h = 0;

              std::istringstream ss(cleaned);
              if ((ss >> x) && (ss >> y) && (ss >> w) && (ss >> h) && w > 0 && h > 0)
              {
                desc.position = {x, y};
                desc.size     = {w, h};
              }
            }

            auto fut = viz->create_subwindow_from_description(desc);
            fut.get();

            sv->gui_created = true;
          }

          // Update the GUI:
          // (We don't need to wait for the future result, just move on)
          // auto fut =
          viz->subwindow_update_visualization(obs, sv->sensor_label, &sv->extra_parameters);
        }
        catch (const std::exception& e)
        {
          MRPT_LOG_ERROR_STREAM(
              "Error in GUI updater worker thread:\n"
              << mrpt::exception_to_str(e));
        }
      };

      try
      {
        auto fut = gui_updater_threadpool_.enqueue(func);
        (void)fut;
      }
      catch (const std::runtime_error&)
      {
        // Pool already stopped (app shutting down): drop this task.
      }
    }
  }

  MRPT_TRY_END
}

void RawDataSourceBase::attachToDataConsumer(RawDataConsumer& rdc)
{
  // TODO(jlbc) fix shared_from_this()??
  // Locked: mola_launcher initializes modules in parallel threads, so two
  // consumers attaching to the same data source would otherwise race on rdc_.
  std::lock_guard<std::mutex> lck(rdc_mtx_);
  rdc_.push_back(&rdc);  // rdc.getAsPtr();
}

void RawDataSourceBase::applyLidarBeamCorrection(
    const CObservation::Ptr& obs, const std::string& topic) const
{
  auto& all = beamCorrections();
  if (all.count == 0)
  {
    return;  // the usual case: no data source has corrections
  }
  std::shared_ptr<LidarBeamCorrection> corrections;
  {
    const std::lock_guard<std::mutex> lck(all.mtx);
    if (const auto it = all.bySource.find(this); it != all.bySource.end())
    {
      corrections = it->second;
    }
  }
  if (!corrections)
  {
    return;
  }
  if (const auto summary = corrections->apply(obs, topic); summary)
  {
    MRPT_LOG_INFO_STREAM(*summary);
  }
}

void RawDataSourceBase::prepareObservationBeforeFrontEnds(const CObservation::Ptr& obs) const
{
  MRPT_TRY_START

  using namespace mrpt::obs;

  // These operations are optional:
  if (!force_load_lazy_load_)
  {
    obs->load();
  }

  // Sensor-specific:
  if (auto o_velo = mrpt::ptr_cast<CObservationVelodyneScan>::from(obs); o_velo)
  {
    if (o_velo->point_cloud.size() == 0)
    {
      // Generate point timestamps & RING ID:
      mrpt::obs::CObservationVelodyneScan::TGeneratePointCloudParameters p;
      p.generatePerPointTimestamp = true;
      p.generatePointsForLaserID  = true;
      o_velo->generatePointCloud(p);
    }

    const auto& pc = o_velo->point_cloud;
    ASSERT_EQUAL_(pc.x.size(), pc.y.size());
    ASSERT_EQUAL_(pc.x.size(), pc.z.size());
    ASSERT_EQUAL_(pc.x.size(), pc.intensity.size());
    ASSERT_EQUAL_(pc.x.size(), pc.laser_id.size());
    ASSERT_EQUAL_(pc.x.size(), pc.timestamp.size());
  }
  MRPT_TRY_END
}

void RawDataSourceBase::sendOfflineEntryToFrontEnds(const mrpt::obs::CSensoryFrame::Ptr& sf)
{
  ASSERT_(sf);
  for (const auto& obs : *sf)
  {
    if (obs)
    {
      sendObservationsToFrontEnds(obs);
    }
  }
}

void RawDataSourceBase::notifyOfflineReplayEnded() { onDatasetPlaybackEnds(); }

void RawDataSourceBase::onDatasetPlaybackEnds()
{
  if (!quit_mola_app_on_dataset_end_)
  {
    return;  // do nothing
  }

  this->requestShutdown();  // Quit mola app
}
