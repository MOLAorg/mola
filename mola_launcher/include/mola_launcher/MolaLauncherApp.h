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
#pragma once

#include <mola_kernel/interfaces/ExecutableBase.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/system/COutputLogger.h>
#include <mrpt/system/CTimeLogger.h>

#include <atomic>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace mola
{
class OfflineReplay;

/** Main launcher for a MOLA system. See mola-cli for a ready-to-use program.
 * \ingroup mola_launcher_grp */
class MolaLauncherApp : public mrpt::system::COutputLogger
{
 public:
  MolaLauncherApp();
  virtual ~MolaLauncherApp();

  /** @name SLAM system setup
   * @{ */

  /** Prepares the SLAM system based on a YAML configuration file.
   * See [mola]/demos/ for example YAML files.
   * At this point, MOLA module libraries are searched in a list of paths
   * and loaded for their classes to be available in name-based class
   * factories. Modules must be named "libmola*" to be loaded.
   * \sa addPathModuleLibs, scanAndLoadLibraries
   */
  void setup(
      const mrpt::containers::yaml& cfg, const std::optional<std::string>& basePath = std::nullopt);

  /** (Blocking call) Launch sensor and worker threads and enters into an
   * infinite loop executing the SLAM system, until shutdown() is called
   * (e.g. from another thread or a signal handler). */
  void spin();

  /** Attempts to do a clean shutdown of the system, giving all threads an
   * opportunity to end and save any pending data, etc. \sa spin() */
  void shutdown();

  /** Asks spin() to exit its main loop as soon as possible, without doing any
   * of the actual shutdown work. It only stores into an atomic flag, hence it
   * is async-signal-safe and can be called from a signal handler. Callers are
   * then expected to invoke shutdown() from a regular thread, e.g. right after
   * spin() returns. \sa spin(), shutdown() */
  void requestSpinExit();

  /** True if the offline replay (Parameters::offline_replay) ended because of
   *  an error, e.g. a dataset that cannot be read. */
  [[nodiscard]] bool offlineReplayFailed() const { return offline_replay_failed_; }

  /** True if a module ended because of an exception: in its initialization
   *  (e.g. a dataset that cannot be found), its main loop or onQuit(). */
  [[nodiscard]] bool moduleFailed() const { return module_failed_; }

  /** @} */

  /** @name MOLA module listing, paths, finding, etc.
   * @{ */

  /** Adds a directory to the list of paths to search for MOLA modules
   * (.so/.dll) when setup() is called.
   * The environment variable MOLA_MODULES_LIB_PATH (`path1[:path2[:...]]`) is
   * automatically added at class construction.
   * \note Default is `CMAKE_LIBRARY_OUTPUT_DIRECTORY`.
   */
  void addPathModuleLibs(const std::string& path);

  /** Adds a directory to the list of paths to search for MOLA module source
   * and shared files.
   * The environment variable MOLA_MODULES_SHARED_PATH (`path1[:path2[:...]]`)
   * is automatically added at class construction.
   *
   * \note Default is `${MOLA_SOURCE_DIR}/modules/`
   */
  void addPathModuleSources(const std::string& path);

  /** Returns a copy of the current list of paths in which this object
   * will try to look for MOLA modules compiled binaries.
   * \sa addPathModuleLibs
   */
  std::vector<std::string> getModuleLibPaths() const { return lib_search_paths_; }

  /** Returns a copy of the current list of paths in which this object
   * will try to look for MOLA modules shared files.
   * \sa addPathModuleSources
   */
  std::vector<std::string> getModuleSourcePaths() const { return shared_search_paths_; }

  /** Returns the current list of loaded module dynamic libraries. */
  std::vector<std::string> getLoadedModules();

  /** Returns all currently-running modules whose implementation is (or
   * derives from) T, e.g. `findModulesOfType<mola::LidarOdometry>()`.
   * Useful for callers that need to reach a specific module instance to
   * invoke type-specific methods beyond the generic ExecutableBase API.
   */
  template <typename T>
  std::vector<std::shared_ptr<T>> findModulesOfType() const
  {
    std::vector<std::shared_ptr<T>> ret;
    std::lock_guard<std::mutex>     lck(running_threads_mtx_);
    for (const auto& th : running_threads_)
    {
      if (auto p = std::dynamic_pointer_cast<T>(th.second.impl); p)
      {
        ret.push_back(p);
      }
    }
    return ret;
  }

  /** Returns the absolute path of the root directory where the given module
   * shared files can be found. For BUILD_INTERFACE, this should be the root
   * of each repository source. For INSTALL_INTERFACE, it should be
   * <INSTALL_PREFIX>/share/<MODULE_NAME>/
   *
   * Returns an empty string if module is not found.
   *
   * \sa scanForModuleSharedDirectories() to search for all module paths.
   */
  std::string findModuleSharedDir(const std::string& moduleName) const;

  /** @} */

  /** @name SLAM system control & monitoring
   * @{ */

  /** @} */

  /** Scans and loads MOLA module libraries. This is automatically called
   * within setup(), but it's provided here in case a user want to only load
   * modules for use the RTTI machinery on them without setting up a complete
   * SLAM system.
   * \sa addPathModuleLibs, setup
   */
  void scanAndLoadLibraries();

  using module_name_t        = std::string;
  using module_shared_path_t = std::string;

  /** Scans the shared directories and returns a list with found modules and
   * their shared directory. */
  std::map<module_name_t, module_shared_path_t> scanForModuleSharedDirectories() const;

  /** Time profiler. It's enabled/disabled status will be inherited (by
   * default, unless set otherwise in their YAML config files) by all
   * modules created upon the call to setup() */
  mrpt::system::CTimeLogger profiler_{true, "MolaLauncherApp"};

  /** Enabled from mola-cli with `--profiler-whole` to save full profile stats
   * to .m files at program end.
   */
  std::optional<ProfilerSaverAtDtor> profiler_dtor_save_stats_;

  struct Parameters
  {
    bool enforce_initialize_one_at_a_time{false};

    /** Offline replay mode (see mola::OfflineReplay): instead of playing back
     * in real time, the entries of the dataset sources are delivered in order,
     * each one once every module is idle, so no input is ever dropped and runs
     * are reproducible. Every data source must be a mola::OfflineDatasetSource.
     * The playback speed of the sources (e.g. `time_warp_scale` or the GUI
     * dataset panel) is used as a speed cap (0: as fast as possible), and their
     * pause button works; seeking does not. Set from the environment variable
     * `MOLA_OFFLINE_REPLAY` (default: false) at construction, or with
     * `mola-cli --offline-replay`. */
    bool offline_replay{false};
  };

  Parameters launcher_params_;

 private:
  struct InfoPerRunningThread
  {
    Yaml                yaml_cfg_block;
    ExecutableBase::Ptr impl;
    std::thread         executor;
    std::string         name;
    double              execution_rate{10.0};  //!< (Hz)
    int                 launch_priority{0};
    std::atomic_bool    initialization_done{false};
    std::atomic_bool    this_thread_must_end{false};
  };
  /** Indexed by `name` */
  std::map<std::string, InfoPerRunningThread> running_threads_;

  /** Protects the structure of running_threads_ (not the modules), for module
   * lookups from other threads while shutdown() empties it. Never hold it
   * while destroying modules: their destructors may join threads that are
   * doing a lookup. */
  mutable std::mutex running_threads_mtx_;

  /** Used to enforce a one-by-one module initialization */
  std::condition_variable thread_launch_condition_;
  /** Used together with thread_launch_condition_ */
  std::mutex thread_launch_init_mtx_;

  /** Number of threads which are not done yet with initilize()
   * This is incremented before launching each thread from the main thread,
   * then decreased by each thread after initialization is done. The main
   * spinOnce() loop is not executed until this global variable is zero, i.e.
   * all modules are correctly initialized.
   */
  std::atomic<int> pending_initializations_{0};

  void executor_thread(InfoPerRunningThread& rds);  //!< Thread func.

  /** Offline replay mode: thread running the replay of all data sources. */
  void        offline_replay_thread();
  std::thread offline_replay_thread_;
  /** The running replay, to forward pause/speed changes and stop requests. */
  OfflineReplay*     offline_replay_ = nullptr;
  mutable std::mutex offline_replay_mtx_;
  /** Set by shutdown(), also before the replay starts. */
  std::atomic_bool offline_replay_stop_{false};
  std::atomic_bool offline_replay_failed_{false};
  std::atomic_bool module_failed_{false};

  /** Set to true to command all running threads to exit */
  std::atomic_bool threads_must_end_{false};
  std::thread::id  spin_thread_id_;
  std::atomic_bool spin_is_running_{false};

  /** Paths to search for libraries (libmola-xxx.{so,dll}).
   * Used in setup(), can be added to via addPathModuleLibs() */
  std::vector<std::string> lib_search_paths_{};

  /** Paths to search for module sources/shared files.
   * Used in findModuleRootDir(), can be added to via addPathModuleSources()
   */
  std::vector<std::string> shared_search_paths_{};

  /** Implementation for nameServer in the ExecutableBase interface */
  ExecutableBase::Ptr nameServerImpl(const std::string& name);

  /** Household tasks to be done while in the infinite main loop. */
  void internal_spin_tasks();

  template <typename T>
  void stopAllThreadsOfType()
  {
    // signal them to end:
    for (auto& th : running_threads_)
    {
      InfoPerRunningThread& rds = th.second;
      if (auto p = dynamic_cast<T*>(rds.impl.get()); p != nullptr)
      {
        if (!rds.executor.joinable() || rds.this_thread_must_end) continue;  // nothing to do

        rds.this_thread_must_end = true;
        MRPT_LOG_DEBUG_FMT(
            "stopAllThreadsOfType<>: Requesting end of thread '%s'.", rds.name.c_str());
        // and wait for them:
        if (rds.executor.joinable())
        {
          rds.executor.join();
          MRPT_LOG_DEBUG_FMT(
              "stopAllThreadsOfType<>: thread '%s' successfully "
              "ended.",
              rds.name.c_str());
        }
      }
    }
    MRPT_LOG_DEBUG("stopAllThreadsOfType<> done.");
  }
};

}  // namespace mola
