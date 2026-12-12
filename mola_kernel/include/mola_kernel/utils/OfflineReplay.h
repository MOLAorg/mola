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
 * @file   OfflineReplay.h
 * @brief  Ordered, lossless, deterministic replay of offline datasets
 * @author Jose Luis Blanco Claraco
 * @date   Dec 11, 2026
 */
#pragma once

#include <mola_kernel/interfaces/BusyStatusProvider.h>
#include <mola_kernel/interfaces/OfflineDatasetSource.h>
#include <mola_kernel/interfaces/RawDataConsumer.h>
#include <mrpt/core/Clock.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/rtti/CObject.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <vector>

namespace mola
{
/** One dataset entry, as delivered by OfflineReplay.
 * \ingroup mola_kernel_grp */
struct ReplayStep
{
  /// 0, 1, 2... across all sources, in delivery order.
  size_t step = 0;
  /// Number of entries the replay will deliver if it is not stopped earlier.
  size_t total_steps = 0;
  /// Index of the source, in add_source() order.
  size_t source_index = 0;
  /// Index of the entry within its source.
  size_t entry_index = 0;
  /// Entry stamp used for merging and pacing: the earliest observation stamp
  /// in the frame (for an entry without stamps, the previous stamp of its
  /// source; entries before the first stamp of their source get a default
  /// stamp and are not paced).
  mrpt::Clock::time_point stamp;
  /// The observations of the entry, already loaded (never null). An
  /// observation whose load() failed is delivered unloaded, so that only the
  /// consumers using it get the error, from their own load() call.
  mrpt::obs::CSensoryFrame::Ptr frame;
};

/** Replays one or more offline datasets into a set of consumers, entry by
 * entry: ordered, lossless and deterministic.
 *
 * For each entry:
 *  1. `on_entry` (optional hook);
 *  2. the entry's observations are delivered to each consumer, consumer by
 *     consumer in registration order, each one getting what its selector picks
 *     from the entry (default: every observation, in frame order);
 *  3. it waits until every busy provider (BusyStatusProvider) reports
 *     `isBusy() == false`: consumers implementing that interface are found
 *     automatically, others can be added with add_busy_provider(). Providers
 *     may hand work to each other, in any registration order, as long as work
 *     flows one way (no cycles);
 *  4. `after_step` (optional hook), which may end the input there.
 *
 * Entries are read (and their lazy-load observations loaded) ahead of the
 * delivery, on a background thread, which is the only one touching the sources
 * while run() is active. Entries of several sources are merged by stamp (ties:
 * source index, then entry index); a source whose stamps go backwards is still
 * replayed in its own entry order, with a warning.
 *
 * At the end of the input, `on_end_of_input` runs (default: for each busy
 * provider in registration order, `onEndOfInput()` and wait until all of them
 * are idle; repeated once per provider, so that input released by a provider
 * flushed later is flushed too).
 *
 * The consumers must follow the contract documented in BusyStatusProvider.
 * The driver does not build datasets, pick observations (selectors do), write
 * outputs or print progress.
 *
 * \ingroup mola_kernel_grp
 */
class OfflineReplay
{
 public:
  /** Which observations of an entry a consumer gets, in delivery order. */
  using Selector = std::function<std::vector<mrpt::obs::CObservation::ConstPtr>(
      const mrpt::obs::CSensoryFrame&)>;

  struct Options
  {
    /// Entries read ahead of the delivery. 0: read on the calling thread.
    /// Keep it well below the number of recent entries a source keeps loaded
    /// (mola::RawlogDataset: the last 64 read).
    size_t read_ahead_depth = 16;

    /// Pacing: 0 = as fast as possible; otherwise, a speed cap as a multiple
    /// of real time (1 = real time), from the entry stamps. The waits are
    /// short sleeps, so stop, pause and speed changes take effect meanwhile.
    double max_speed = 0;

    /// Polling period of the busy providers (and of the pause state).
    std::chrono::microseconds busy_poll_period{1000};

    /// Optional wall clock for pacing, in seconds, and the matching sleep.
    /// Default (empty): the system steady clock. Meant for tests.
    std::function<double()>     pacing_now;
    std::function<void(double)> pacing_sleep;
  };

  struct Stats
  {
    size_t entries      = 0;  ///< Entries delivered (by the last run())
    size_t observations = 0;  ///< Calls to RawDataConsumer::onNewObservation()
    double wall_time    = 0;  ///< Duration of the last run() [s]
  };

  OfflineReplay();
  explicit OfflineReplay(const Options& opts);
  ~OfflineReplay();

  OfflineReplay(const OfflineReplay&)            = delete;
  OfflineReplay& operator=(const OfflineReplay&) = delete;
  OfflineReplay(OfflineReplay&&)                 = delete;
  OfflineReplay& operator=(OfflineReplay&&)      = delete;

  /** Adds a dataset source, replaying its entries [first, last) (clamped to
   *  its size when run() starts). The add_*() methods and the hooks must be set
   *  before run(). */
  void add_source(
      std::shared_ptr<OfflineDatasetSource> src, size_t first = 0,
      size_t last = std::numeric_limits<size_t>::max());

  /** Adds a consumer. Delivery is consumer by consumer, in registration order,
   *  for each entry. A consumer implementing BusyStatusProvider is also waited
   *  for. An empty selector delivers all the observations of each entry. */
  void add_consumer(RawDataConsumer* consumer, Selector select = {});

  /** Another module to wait for after each entry, e.g. a state estimator fed
   *  by a consumer, not by the replay. */
  void add_busy_provider(BusyStatusProvider* p);

  /// @name Optional hooks
  /// @{

  /// Called for each entry, before delivering it.
  std::function<void(const ReplayStep&)> on_entry;

  /// Called for each entry, after delivery and once all busy providers are
  /// idle. Returning false ends the input there (on_end_of_input still runs).
  std::function<bool(const ReplayStep&)> after_step;

  /// Replaces the default end-of-input behavior: for each busy provider, in
  /// registration order, onEndOfInput() and then wait_until_idle(), as many
  /// rounds as providers.
  std::function<void()> on_end_of_input;
  /// @}

  /** Replays everything. Blocks until all entries are delivered and the end
   *  of input is processed, after_step() returns false, request_stop() is
   *  called, or an exception (from a source, consumer or hook) is thrown, which
   *  is propagated once the read-ahead thread has stopped. */
  void run();

  /** Aborts run() as soon as possible: before the next entry, or while paused,
   *  pacing or waiting for busy providers, without the end-of-input processing
   *  (or in the middle of it, before the next onEndOfInput() call). A stop
   *  requested before run() makes it return at once, without touching the
   *  sources. Async-signal-safe: it only sets an atomic flag. */
  void request_stop();

  /** While paused, run() delivers nothing. Thread-safe. */
  void               set_paused(bool paused);
  [[nodiscard]] bool paused() const;

  /** Changes Options::max_speed. Thread-safe. */
  void set_max_speed(double speed);

  /** Blocks until every busy provider reports isBusy() == false, in as many
   *  polls in a row as there are providers (or until a stop is requested).
   *  For custom on_end_of_input hooks. */
  void wait_until_idle() const;

  [[nodiscard]] Stats stats() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

/** Selector picking the first observation whose class is (or derives from)
 *  one of the given classes, trying the classes in list order: the legacy
 *  "one observation per entry" pick of the LiDAR odometry CLIs.
 *  Returns nothing if no observation matches.
 * \ingroup mola_kernel_grp */
OfflineReplay::Selector select_first_of_classes(
    std::vector<const mrpt::rtti::TRuntimeClassId*> classes);

}  // namespace mola
