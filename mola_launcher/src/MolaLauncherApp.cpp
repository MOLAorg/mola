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
 * @file   MolaLauncherApp.h
 * @brief  Main launcher for MOLA systems
 * @author Jose Luis Blanco Claraco
 * @date   Nov 28, 2018
 */

/** \defgroup mola_launcher_grp mola-launcher: Library to load and launch MOLA
 * systems
 */

#include <mola_kernel/interfaces/BusyStatusProvider.h>
#include <mola_kernel/interfaces/Dataset_UI.h>
#include <mola_kernel/interfaces/FilterBase.h>
#include <mola_kernel/interfaces/OfflineDatasetSource.h>
#include <mola_kernel/interfaces/RawDataSourceBase.h>
#include <mola_kernel/utils/OfflineReplay.h>
#include <mola_launcher/MolaLauncherApp.h>
#include <mola_yaml/yaml_helpers.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/core/get_env.h>
#include <mrpt/system/CDirectoryExplorer.h>
#include <mrpt/system/CRateTimer.h>
#include <mrpt/system/CTicTac.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/system/memory.h>
#include <mrpt/system/string_utils.h>
#include <mrpt/system/thread_name.h>

#include <chrono>
#include <iostream>
#include <optional>
#include <thread>

#include "MolaDLL_Loader.h"

#if STD_FS_IS_EXPERIMENTAL
#include <experimental/filesystem>
namespace fs = std::experimental::filesystem;
#else
#include <filesystem>
namespace fs = std::filesystem;
#endif

using namespace mola;

namespace
{
/** Length of the window used to evaluate the actual execution rate of each
 * module thread, and the minimum fraction of the desired rate below which a
 * warning is emitted. */
constexpr double RATE_CHECK_WINDOW_SECONDS = 30.0;
constexpr double RATE_CHECK_MIN_RATIO      = 0.8;

void safe_add_to_list(const std::string& path, std::vector<std::string>& lst)
{
  if (mrpt::system::directoryExists(path)) lst.push_back(path);
}

void from_env_var_to_list(
    const std::string& env_var_name, std::vector<std::string>& lst,
    const std::string& subStringPattern = {})
{
#if defined(_WIN32)
  const auto delim = std::string(";");
#else
  const auto delim = std::string(":");
#endif

  const auto               additionalPaths = mrpt::get_env<std::string>(env_var_name);
  std::vector<std::string> pathList;
  mrpt::system::tokenize(additionalPaths, delim, pathList);

  // Append to list:
  for (const auto& path : pathList)
  {
    if (!subStringPattern.empty() && path.find(subStringPattern) == std::string::npos)
    {
      continue;
    }
    safe_add_to_list(path, lst);
  }
}

// Relative vs absolute paths:
std::string relative_to_abs_path(
    const std::string& path, const std::optional<std::string>& basePath)
{
  if (!basePath) return path;

  fs::path f = path;
  if (f.is_relative())
  {
    f = fs::path(*basePath) / f;
    return f;
  }
  else
    return path;
}

/// In offline replay mode, the data sources read by the replay driver.
RawDataSourceBase* replayedSource(const ExecutableBase::Ptr& m)
{
  auto* rds = dynamic_cast<RawDataSourceBase*>(m.get());
  if (rds == nullptr || dynamic_cast<const OfflineDatasetSource*>(m.get()) == nullptr)
  {
    return nullptr;
  }
  return rds;
}
}  // namespace

MolaLauncherApp::MolaLauncherApp() : mrpt::system::COutputLogger("MolaLauncherApp")
{
  // Add build-time predefined path:
  safe_add_to_list(BUILDTIME_MOLA_MODULES_LIB_PATH, lib_search_paths_);
  safe_add_to_list(BUILDTIME_MOLA_MODULES_SHARED_PATH, shared_search_paths_);

  // Add paths from environment variable:
  from_env_var_to_list("MOLA_MODULES_LIB_PATH", lib_search_paths_);
  from_env_var_to_list("MOLA_MODULES_SHARED_PATH", shared_search_paths_);

  // do not filter these ones by *directory* name, since *filenames* will be
  // filtered later on:
  from_env_var_to_list("LD_LIBRARY_PATH", lib_search_paths_);

  launcher_params_.offline_replay = mrpt::get_env<bool>("MOLA_OFFLINE_REPLAY", false);
}

MolaLauncherApp::~MolaLauncherApp()
{
  if (running_threads_.empty())
  {
    return;
  }
  this->shutdown();
}

// Ordered shut down:
void MolaLauncherApp::shutdown()
{
  using namespace std::chrono_literals;

  MRPT_LOG_INFO_STREAM(
      "shutdown(): Shutting down " << running_threads_.size() << " module threads...");

  // The offline replay feeds the modules: stop it first.
  if (offline_replay_thread_.joinable())
  {
    {
      std::lock_guard<std::mutex> lck(offline_replay_mtx_);
      offline_replay_stop_ = true;
      if (offline_replay_ != nullptr)
      {
        offline_replay_->request_stop();
      }
    }
    offline_replay_thread_.join();
  }

  // Stop data sources first
  MRPT_LOG_DEBUG("shutdown(): stopping RawDataSourceBase modules.");
  stopAllThreadsOfType<RawDataSourceBase>();
  std::this_thread::sleep_for(50ms);

  // End all threads:
  MRPT_LOG_DEBUG("shutdown(): stopping all other modules.");
  for (auto& ds : running_threads_)
  {
    if (ds.second.executor.joinable())
    {
      ds.second.this_thread_must_end = true;
      MRPT_LOG_DEBUG_FMT("shutdown(): stopping '%s'.", ds.second.name.c_str());
      ds.second.executor.join();
    }
  }
  MRPT_LOG_INFO("shutdown(): Done.");

  // Destroy the modules out of the map, and with the lock released: a module
  // thread still running until its own destructor (e.g. a ROS node spinner)
  // may look up other modules meanwhile, and must then find none.
  {
    std::map<std::string, InfoPerRunningThread> modules;
    {
      std::lock_guard<std::mutex> lck(running_threads_mtx_);
      modules.swap(running_threads_);
    }
  }

  threads_must_end_ = true;
  // we need to wait for the end of spin, only if we are now in a different
  // thread:
  if (std::this_thread::get_id() != spin_thread_id_)
  {
    MRPT_LOG_DEBUG("shutdown(): Waiting for the end of spin().");
    while (spin_is_running_)
    {
      std::this_thread::sleep_for(10ms);
    }
    MRPT_LOG_DEBUG("shutdown(): spin() ended.");
  }
}

void MolaLauncherApp::requestSpinExit()
{
  // Keep this async-signal-safe: a lock-free atomic store and nothing else.
  threads_must_end_ = true;
}

void MolaLauncherApp::addPathModuleLibs(const std::string& path)
{
  lib_search_paths_.push_back(path);
}

std::vector<std::string> MolaLauncherApp::getLoadedModules()
{
  std::vector<std::string> mods;

  const std::map<std::string, LoadedModules>& lst = get_loaded_modules();
  for (const auto& m : lst) mods.push_back(m.second.lib_path);
  return mods;
}

void MolaLauncherApp::scanAndLoadLibraries()
{
  MRPT_TRY_START

  // make sure all available modules are loaded and classes are registered.
  internal_load_lib_modules(*this, lib_search_paths_);

  MRPT_TRY_END
}

void MolaLauncherApp::setup(
    const mrpt::containers::yaml& cfg, const std::optional<std::string>& basePath)
{
  MRPT_TRY_START

  scanAndLoadLibraries();

  MRPT_LOG_INFO(
      "Setting up system from YAML config... (set DEBUG verbosity level to "
      "see full config)");

  // Enable save to stat files at dtor:
  if (profiler_.isEnabledKeepWholeHistory()) profiler_dtor_save_stats_.emplace(profiler_);

  MRPT_LOG_DEBUG_STREAM(
      "Using the following configuration:\n"
      "==================================================\n"
      << cfg << "\n"
      << "==================================================\n");

  // clang-format off
    const std::vector<
        std::pair<std::string, std::function<ExecutableBase::Ptr(const std::string &)>>>
        lstSections = {
            /* modules */
            {
              "modules", [](const std::string &type)
              {
               return mola::ExecutableBase::Factory(type);
              }
            }
    };
  // clang-format on

  // for each YAML file section type:
  //
  // Refer to docs:
  // https://docs.mola-slam.org/latest/concept-slam-configuration-file.html
  //
  for (const auto& section : lstSections)
  {
    const auto& sectName      = section.first;
    const auto& sectGenerator = section.second;

    ASSERTMSG_(cfg.has(sectName), "Missing YAML required entry: `" + sectName + "`");
    const auto& cfg_blk = cfg[sectName];

    // Create each module instance in this section:
    for (const auto& dsMap : cfg_blk.asSequence())
    {
      const auto ds = mrpt::containers::yaml(dsMap);

      ENSURE_YAML_ENTRY_EXISTS(ds, "type");
      ENSURE_YAML_ENTRY_EXISTS(ds, "name");
      ENSURE_YAML_ENTRY_EXISTS(ds, "params");

      // Allow quickly disabling sections:
      if (!ds.getOrDefault("enabled", true))
      {
        continue;
      }

      const auto ds_label = ds["name"].as<std::string>();
      ASSERTMSG_(!ds_label.empty(), "`name` cannot be empty!");
      if (running_threads_.count(ds_label) != 0)
        THROW_EXCEPTION_FMT("Duplicated `name`: %s", ds_label.c_str());

      const auto ds_classname = ds["type"].as<std::string>();
      ASSERTMSG_(!ds_classname.empty(), "`type` cannot be empty!");

      InfoPerRunningThread& info = running_threads_[ds_label];
      // Make a copy of the YAML config block:
      info.yaml_cfg_block = ds;
      info.name           = ds_label;

      // Special case for params to be given in an external file:
      ASSERT_(info.yaml_cfg_block.has("params"));
      auto paramsBlock = info.yaml_cfg_block["params"];
      ASSERT_(paramsBlock.isMap() || paramsBlock.isScalar() || paramsBlock.isNullNode());
      if (paramsBlock.isScalar() && !paramsBlock.isNullNode())
      {
        const auto paramsFile = paramsBlock.as<std::string>();

        const auto absPathParamsFile = relative_to_abs_path(paramsFile, basePath);

        MRPT_LOG_DEBUG_STREAM(
            "'params' block is an external file, loading it from: "
            << paramsFile << " => absolute path:" << absPathParamsFile);

        // Overwrite configuration block: the external file should
        // contain a "params:" YAML map, etc.
        // But keep other map entries apart of "params":
        mola::Yaml old = mola::Yaml::Map();
        for (const auto& [k, v] : info.yaml_cfg_block.asMap())
        {
          if (k.as<std::string>() == "params")
          {
            continue;
          }
          old[k.as<std::string>()] = v;
        }

        // overwrite:
        info.yaml_cfg_block = mola::load_yaml_file(absPathParamsFile);

        // append other entries:
        for (const auto& [k, v] : old.asMap()) info.yaml_cfg_block[k.as<std::string>()] = v;
      }

      MRPT_LOG_INFO_STREAM(
          "Instantiating module `" << ds_label << "` of type `" << ds_classname << "`");
      // Create object (needs to be registered). The class may come from a
      // library that could not be loaded, so report those too:
      try
      {
        info.impl = sectGenerator(ds_classname);
      }
      catch (const std::exception& e)
      {
        THROW_EXCEPTION_FMT("%s%s", e.what(), failed_module_libs_report().c_str());
      }
      ASSERTMSG_(
          info.impl,
          mrpt::format(
              "Error: object for module `%s` of type `%s` couldn't be "
              "constructed from the Factory. Check class type spelling, "
              "and whether the corresponding MOLA module is loaded.%s",
              ds_label.c_str(), ds_classname.c_str(), failed_module_libs_report().c_str()));

      // Inherit verbosity level:
      auto verb_level = this->getMinLoggingLevel();
      // override it if present:
      const auto verbLvl = ds.getOrDefault<std::string>("verbosity_level", "");
      if (!verbLvl.empty())
      {
        verb_level = mrpt::typemeta::TEnumType<mrpt::system::VerbosityLevel>::name2value(verbLvl);
      }
      info.impl->setMinLoggingLevel(verb_level);

      // Default logger name, can be changed in initilize() if desired
      const auto logName = ds_classname + std::string(":") + ds_label;
      info.impl->setLoggerName(logName);
      info.execution_rate  = ds.getOrDefault<double>("execution_rate", 1.0);
      info.launch_priority = info.impl->launchOrderPriority();

      info.impl->setModuleInstanceName(logName);

      info.impl->profiler_.setName(logName);
      info.impl->profiler_.enable(profiler_.isEnabled());
      if (profiler_.isEnabledKeepWholeHistory())
      {
        info.impl->profiler_.enableKeepWholeHistory(true);
        // Enable save to CSV at dtor:
        info.impl->profiler_dtor_save_stats_.emplace(info.impl->profiler_);
      }

      info.impl->nameServer_ =
          std::bind(&MolaLauncherApp::nameServerImpl, this, std::placeholders::_1);
    }
  }

  MRPT_LOG_DEBUG_STREAM("All modules have been created");

  MRPT_TRY_END
}

void MolaLauncherApp::spin()
{
  struct RunningGuard
  {
    RunningGuard(const std::function<void()>& runAtStart, const std::function<void()>& runAtEnd)
        : runAtEnd_(runAtEnd)
    {
      runAtStart();
    }
    ~RunningGuard() { runAtEnd_(); }
    const std::function<void()> runAtEnd_;
  };
  RunningGuard runningGuard(
      [this]() { spin_is_running_ = true; }, [this]() { spin_is_running_ = false; });

  MRPT_TRY_START

  // Offline replay: every data source must be an offline dataset.
  if (launcher_params_.offline_replay)
  {
    for (const auto& [name, th] : running_threads_)
    {
      // Filters are fed by other sources, so they are fine:
      if (dynamic_cast<const RawDataSourceBase*>(th.impl.get()) != nullptr &&
          dynamic_cast<const FilterBase*>(th.impl.get()) == nullptr &&
          replayedSource(th.impl) == nullptr)
      {
        THROW_EXCEPTION_FMT(
            "Offline replay mode (MOLA_OFFLINE_REPLAY / --offline-replay) needs every data source "
            "to be an offline dataset (mola::OfflineDatasetSource), but module `%s` is not.",
            name.c_str());
      }
    }
    MRPT_LOG_INFO(
        "Offline replay mode: dataset entries are delivered in order, each one once every "
        "module is idle. Seeking from the dataset panel is not supported in this mode.");
  }

  // Launch working threads:
  // ---------------------------------
  // Sort by launch priority:
  {
    std::multimap<int, std::string> lst;
    std::transform(
        running_threads_.begin(), running_threads_.end(), std::inserter(lst, lst.begin()),
        [](auto& ds) { return std::make_pair(ds.second.launch_priority, ds.second.name); });

    for (auto& name : lst)
    {
      // atomic counter. See docs in the variable declaration (in the .h)
      pending_initializations_++;

      auto& ds    = running_threads_[name.second];
      ds.executor = std::thread(&MolaLauncherApp::executor_thread, this, std::ref(ds));

      // Wait until the new thread is done with its initialization():
      if (launcher_params_.enforce_initialize_one_at_a_time)
      {
        std::unique_lock<std::mutex> lock(thread_launch_init_mtx_);
        thread_launch_condition_.wait_for(
            lock, std::chrono::milliseconds(5),
            [&ds, this] { return !threads_must_end_ && ds.initialization_done; });
      }
    }
  }

  if (launcher_params_.offline_replay)
  {
    offline_replay_thread_ = std::thread(&MolaLauncherApp::offline_replay_thread, this);
  }

  // Main SLAM/Localization infinite loop
  // -------------------------------------------
  MRPT_LOG_INFO(
      "\n"
      "╔═══════════════════════════════════════╦═════════════════════════════════╗\n"
      "║  Entering main MOLA application loop  ║ > CTRL+C for mola-cli to quit < ║\n"
      "╚═══════════════════════════════════════╩═════════════════════════════════╝");

  spin_thread_id_ = std::this_thread::get_id();
  while (!threads_must_end_)
  {
    using namespace std::chrono_literals;
    std::this_thread::sleep_for(200ms);
    internal_spin_tasks();
  }
  MRPT_LOG_INFO("Main SLAM/localization loop ended.");

  MRPT_TRY_END
}

void MolaLauncherApp::executor_thread(InfoPerRunningThread& rds)
{
  try
  {
    if (threads_must_end_)
    {
      return;
    }

    // Initilize:
    MRPT_LOG_DEBUG_STREAM(
        "Thread started for module named `" << rds.name
                                            << "` (launch priority=" << rds.launch_priority << ")");

    // Set thread name (for debuggers)
    mrpt::system::thread_name(rds.name);

    // Ensure that modules initialize one by one, if so defined:
    std::unique_ptr<std::unique_lock<std::mutex>> lock;
    if (launcher_params_.enforce_initialize_one_at_a_time)
      lock = std::make_unique<std::unique_lock<std::mutex>>(thread_launch_init_mtx_);

    rds.impl->initialize(rds.yaml_cfg_block);

    // Notify that we are done with initialization:
    rds.initialization_done = true;
    thread_launch_condition_.notify_one();
    pending_initializations_--;

    lock.reset();  // unlock at dtor, if created

    mrpt::system::CRateTimer timer(rds.execution_rate);

    // In offline replay mode, the replay thread feeds the data sources instead:
    const bool spunByOfflineReplay =
        launcher_params_.offline_replay && replayedSource(rds.impl) != nullptr;

    // Offline dataset sources replay data at their own pace (they catch up in
    // the next cycle), so for them the launcher rate is just a polling rate and
    // missing it is not an actual problem. The same goes for sources with a
    // playback UI, while they replay a recording rather than a live stream:
    const bool isOfflineDataset =
        dynamic_cast<const OfflineDatasetSource*>(rds.impl.get()) != nullptr;
    const auto* datasetUI          = dynamic_cast<const Dataset_UI*>(rds.impl.get());
    const auto  checkExecutionRate = [&]()
    {
      if (isOfflineDataset)
      {
        return false;
      }
      return datasetUI == nullptr || !datasetUI->datasetUI_enabled();
    };

    // Rate monitoring: an isolated late cycle is normal (e.g. a one-off costly
    // operation), only a sustained rate loss is worth reporting to the user:
    mrpt::system::CTicTac rateWindowTimer;
    size_t                rateWindowCycles = 0;
    size_t                rateWindowLate   = 0;
    rateWindowTimer.Tic();

    while (!threads_must_end_ && !rds.this_thread_must_end && !rds.impl->requestedShutdown())
    {
      // Only if all modules are correctly initialized:
      if (pending_initializations_ == 0 && !spunByOfflineReplay)
      {
        // Run the main module loop code:
        rds.impl->spinOnce();
      }

      // Done, cycle:
      const bool ontime = timer.sleep();

      if (!checkExecutionRate())
      {
        // Restart the window, so it only spans cycles that are monitored:
        rateWindowCycles = 0;
        rateWindowLate   = 0;
        rateWindowTimer.Tic();
        continue;
      }

      rateWindowCycles++;
      if (!ontime)
      {
        rateWindowLate++;
      }

      const double windowTime = rateWindowTimer.Tac();
      if (windowTime < RATE_CHECK_WINDOW_SECONDS)
      {
        continue;
      }

      const double achievedRate = rateWindowCycles / windowTime;
      if (achievedRate < RATE_CHECK_MIN_RATIO * rds.execution_rate)
      {
        MRPT_LOG_WARN_FMT(
            "Could not achieve desired execution rate on thread for module "
            "named `%s`: %.01f Hz achieved vs %.01f Hz desired (%zu late "
            "cycles out of %zu in the last %.01f s).",
            rds.name.c_str(), achievedRate, rds.execution_rate, rateWindowLate, rateWindowCycles,
            windowTime);
      }

      rateWindowCycles = 0;
      rateWindowLate   = 0;
      rateWindowTimer.Tic();
    };

    // Give the module an opportunity to do any extra household tasks before
    // the actual dtors are invoked:
    rds.impl->onQuit();

    if (rds.impl->requestedShutdown())
    {
      threads_must_end_ = true;

      MRPT_LOG_INFO_STREAM("Shutdown requested by module `" << rds.name << "`");
    }
  }
  catch (const std::exception& e)
  {
    MRPT_LOG_ERROR_STREAM(
        "Error: Will shutdown since thread for module named `" << rds.name
                                                               << "` ended due to an exception:\n"
                                                               << mrpt::exception_to_str(e));
    module_failed_    = true;
    threads_must_end_ = true;
  }

  // Note: Do NOT destroy rds.impl here. Module destruction must be
  // deferred to shutdown(), which runs after ALL threads have been
  // joined. Destroying modules here races with other threads that
  // may still hold raw pointers (e.g. RawDataSourceBase::rdc_) to
  // the module being destroyed.
}

ExecutableBase::Ptr MolaLauncherApp::nameServerImpl(const std::string& name)
{
  // Special syntax to sequentially access all existing modules:
  // If the requested name has the format: "[" + <i>, return the i-th
  // module, or nullptr if out of range.
  // This is used by ExecutableBase::findService()
  std::lock_guard<std::mutex> lck(running_threads_mtx_);
  if (name.size() >= 2 && name[0] == '[')
  {
    const auto idx = std::stoul(name.substr(1));
    if (idx >= running_threads_.size())
    {
      return ExecutableBase::Ptr();
    }
    else
    {
      auto it = running_threads_.begin();
      std::advance(it, idx);
      return it->second.impl;
    }
  }  // Regular name request:
  const auto it_th = running_threads_.find(name);
  if (it_th == running_threads_.end())
    return ExecutableBase::Ptr();
  else
    return it_th->second.impl;
}

void MolaLauncherApp::internal_spin_tasks()
{
  MRPT_START

  // Collect memory stats:
  const auto mem_used = mrpt::system::getMemoryUsage();
  profiler_.registerUserMeasure("memory_used", mem_used);

  // Offline replay: pause and speed come from the dataset panel of the sources.
  {
    std::lock_guard<std::mutex> lck(offline_replay_mtx_);
    if (offline_replay_ != nullptr)
    {
      bool                        paused = false;
      std::optional<double>       speed;
      std::lock_guard<std::mutex> lckThreads(running_threads_mtx_);
      for (const auto& [name, th] : running_threads_)
      {
        const auto* ui = dynamic_cast<const Dataset_UI*>(th.impl.get());
        if (ui == nullptr || replayedSource(th.impl) == nullptr)
        {
          continue;
        }
        paused = paused || ui->datasetUI_paused();
        if (!speed)
        {
          speed = ui->datasetUI_playback_speed();
        }
      }
      offline_replay_->set_paused(paused);
      offline_replay_->set_max_speed(speed.value_or(0));
    }
  }

  MRPT_END
}

void MolaLauncherApp::offline_replay_thread()
{
  using namespace std::chrono_literals;
  mrpt::system::thread_name("offline_replay");

  try
  {
    // Sources are only read once every module is initialized:
    const auto mustEnd = [this]() { return threads_must_end_ || offline_replay_stop_; };
    while (pending_initializations_ != 0 && !mustEnd())
    {
      std::this_thread::sleep_for(10ms);
    }
    if (mustEnd())
    {
      return;
    }

    OfflineReplay                   replay;
    std::vector<RawDataSourceBase*> sources;
    std::optional<double>           speed;
    bool                            paused = false;
    {
      std::lock_guard<std::mutex> lck(running_threads_mtx_);
      for (const auto& [name, th] : running_threads_)
      {
        if (auto* rds = replayedSource(th.impl); rds != nullptr)
        {
          replay.add_source(std::dynamic_pointer_cast<OfflineDatasetSource>(th.impl));
          sources.push_back(rds);
          if (const auto* ui = dynamic_cast<const Dataset_UI*>(rds); ui != nullptr)
          {
            // e.g. a source starting paused:
            paused = paused || ui->datasetUI_paused();
            if (!speed)
            {
              speed = ui->datasetUI_playback_speed();
            }
          }
        }
        if (auto* bp = dynamic_cast<BusyStatusProvider*>(th.impl.get()); bp != nullptr)
        {
          replay.add_busy_provider(bp);
        }
      }
    }
    replay.set_max_speed(speed.value_or(0));
    replay.set_paused(paused);

    // Each entry goes out through its own source, to its consumers:
    size_t nObservations = 0;
    replay.on_entry      = [&](const ReplayStep& step)
    {
      sources.at(step.source_index)->sendOfflineEntryToFrontEnds(step.frame);
      nObservations += step.frame->size();
    };

    // Reachable from other threads (pause, speed, stop) while it runs:
    struct Registration
    {
      Registration(MolaLauncherApp& a, OfflineReplay* r) : app(a)
      {
        std::lock_guard<std::mutex> lck(app.offline_replay_mtx_);
        app.offline_replay_ = r;
        if (app.offline_replay_stop_)
        {
          r->request_stop();  // run() then returns at once
        }
      }
      ~Registration()
      {
        std::lock_guard<std::mutex> lck(app.offline_replay_mtx_);
        app.offline_replay_ = nullptr;
      }
      Registration(const Registration&)               = delete;
      Registration&    operator=(const Registration&) = delete;
      MolaLauncherApp& app;
    };
    {
      const Registration registration(*this, &replay);
      replay.run();
    }

    if (mustEnd())
    {
      return;
    }

    const auto st = replay.stats();
    MRPT_LOG_INFO_FMT(
        "Offline replay done: %zu dataset entries, %zu observations, in %.1f s.", st.entries,
        nObservations, st.wall_time);

    // Same as reaching the end of a dataset in timed playback:
    for (auto* rds : sources)
    {
      rds->notifyOfflineReplayEnded();
    }
  }
  catch (const std::exception& e)
  {
    MRPT_LOG_ERROR_STREAM(
        "Error: Will shutdown since the offline replay ended due to an exception:\n"
        << mrpt::exception_to_str(e));
    offline_replay_failed_ = true;
    threads_must_end_      = true;
  }
}

std::map<MolaLauncherApp::module_name_t, MolaLauncherApp::module_shared_path_t>
    MolaLauncherApp::scanForModuleSharedDirectories() const
{
  MRPT_TRY_START

  using direxpl = mrpt::system::CDirectoryExplorer;
  using namespace std::string_literals;

  std::map<module_name_t, module_shared_path_t> found;

  for (const auto& path : shared_search_paths_)
  {
    MRPT_LOG_DEBUG_FMT("[scanForModuleSharedDirectories]: Searching under: `%s`", path.c_str());

    direxpl::TFileInfoList lst;
    direxpl::explore(path, FILE_ATTRIB_DIRECTORY, lst);
    for (const auto& dir : lst)
    {
      if (!mrpt::system::fileExists(dir.wholePath + "/mola-module.yml"s))
      {
        continue;
      }

      found.emplace(dir.name, dir.wholePath);
    }
  }

  return found;

  MRPT_TRY_END
}

std::string MolaLauncherApp::findModuleSharedDir(const std::string& moduleName) const
{
  std::map<module_name_t, module_shared_path_t> lst = scanForModuleSharedDirectories();

  if (auto it = lst.find(moduleName); it != lst.end())
    return it->second;
  else
    return std::string();
}
