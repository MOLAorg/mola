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
 * @file   OfflineReplay.cpp
 * @brief  Ordered, lossless, deterministic replay of offline datasets
 * @author Jose Luis Blanco Claraco
 * @date   Dec 11, 2026
 */

#include <mola_kernel/interfaces/RawDataSourceBase.h>
#include <mola_kernel/utils/OfflineReplay.h>
#include <mrpt/core/exceptions.h>

#include <algorithm>
#include <condition_variable>
#include <deque>
#include <exception>
#include <iostream>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

namespace mola
{
namespace
{
/// One entry read from a source, or the error that reading it threw.
struct Entry
{
  size_t                        source_index = 0;
  size_t                        entry_index  = 0;
  mrpt::Clock::time_point       stamp;
  bool                          stamped = false;  ///< false: no stamp in its source yet
  mrpt::obs::CSensoryFrame::Ptr frame;
  std::exception_ptr            error;
};

/// Earliest valid observation stamp in a frame, if any. Only reads the stamps,
/// so lazy-load observations stay unloaded.
std::optional<mrpt::Clock::time_point> frame_stamp(const mrpt::obs::CSensoryFrame& sf)
{
  std::optional<mrpt::Clock::time_point> t;
  for (const auto& o : sf)
  {
    if (!o || o->timestamp == mrpt::Clock::time_point())
    {
      continue;
    }
    if (!t || o->timestamp < *t)
    {
      t = o->timestamp;
    }
  }
  return t;
}

struct SourceRange
{
  std::shared_ptr<OfflineDatasetSource>  src;
  size_t                                 next = 0;  ///< Next entry to read
  size_t                                 last = 0;  ///< One past the last entry
  std::optional<Entry>                   head;  ///< Read, not emitted yet
  std::optional<mrpt::Clock::time_point> last_stamp;
  bool                                   warned_non_monotonic = false;
};

/// Reads the entries of all sources merged by stamp (ties: source index, then
/// entry index), loading the observations of each emitted entry. Used by one
/// thread at a time.
class MergedReader
{
 public:
  explicit MergedReader(std::vector<SourceRange> sources) : sources_(std::move(sources)) {}

  /// The next entry in merged order, or nothing at the end of all sources.
  std::optional<Entry> next()
  {
    if (!started_)
    {
      // Read here, not in the constructor: all reads happen on one thread.
      started_ = true;
      for (size_t i = 0; i < sources_.size(); i++)
      {
        read_head(i);
      }
    }
    if (pending_error_)
    {
      std::rethrow_exception(std::exchange(pending_error_, nullptr));
    }
    std::optional<size_t> best;
    for (size_t i = 0; i < sources_.size(); i++)
    {
      const auto& h = sources_[i].head;
      if (!h)
      {
        continue;
      }
      // Strictly earlier only: ties go to the lower source index.
      if (!best || h->stamp < sources_[*best].head->stamp)
      {
        best = i;
      }
    }
    if (!best)
    {
      return std::nullopt;
    }
    Entry e = std::move(*sources_[*best].head);
    sources_[*best].head.reset();
    try
    {
      read_head(*best);
    }
    catch (...)
    {
      // Thrown on the next call: this entry was read fine and is delivered.
      pending_error_ = std::current_exception();
    }

    // Data sources correct LiDAR beams as they send observations, but these
    // go to the consumers directly: correct them here, once loaded. A cloud
    // is corrected at most once, so sources that already did it are fine.
    const auto* rds = dynamic_cast<const RawDataSourceBase*>(sources_[e.source_index].src.get());
    for (const auto& o : *e.frame)
    {
      if (!o)
      {
        continue;
      }
      try
      {
        o->load();
      }
      catch (const std::exception&)
      {
        // Left unloaded: a consumer that uses it gets the error from its own
        // load() call, and the others are not affected.
        continue;
      }
      if (rds != nullptr)
      {
        rds->applyLidarBeamCorrection(o);
      }
    }
    return e;
  }

 private:
  void read_head(size_t srcIdx)
  {
    auto& s = sources_[srcIdx];
    if (s.next >= s.last)
    {
      return;
    }
    Entry e;
    e.source_index = srcIdx;
    e.entry_index  = s.next++;
    e.frame        = s.src->datasetGetObservations(e.entry_index);
    if (!e.frame)
    {
      e.frame = mrpt::obs::CSensoryFrame::Create();
    }
    if (const auto t = frame_stamp(*e.frame); t)
    {
      if (s.last_stamp && *t < *s.last_stamp && !s.warned_non_monotonic)
      {
        s.warned_non_monotonic = true;
        std::cerr << "[OfflineReplay] Warning: the stamps of source #" << srcIdx
                  << " go backwards at entry " << e.entry_index
                  << ": its entries are replayed in their own order.\n";
      }
      s.last_stamp = *t;
    }
    // An entry without stamps keeps the previous stamp of its source:
    e.stamped = s.last_stamp.has_value();
    e.stamp   = s.last_stamp.value_or(mrpt::Clock::time_point());
    s.head    = std::move(e);
  }

  std::vector<SourceRange> sources_;
  bool                     started_ = false;
  std::exception_ptr       pending_error_;
};

/// Runs a MergedReader on a background thread, up to `depth` entries ahead.
class ReadAhead
{
 public:
  ReadAhead(MergedReader& reader, size_t depth)
      : reader_(reader), depth_(depth), thread_([this]() { run(); })
  {
  }

  ~ReadAhead()
  {
    {
      std::lock_guard<std::mutex> lck(mtx_);
      stop_ = true;
    }
    cv_.notify_all();
    thread_.join();
  }

  ReadAhead(const ReadAhead&)            = delete;
  ReadAhead& operator=(const ReadAhead&) = delete;
  ReadAhead(ReadAhead&&)                 = delete;
  ReadAhead& operator=(ReadAhead&&)      = delete;

  /// The next entry, or nothing at the end. Rethrows what reading it threw.
  std::optional<Entry> next()
  {
    std::unique_lock<std::mutex> lck(mtx_);
    cv_.wait(lck, [this]() { return !queue_.empty() || finished_; });
    if (queue_.empty())
    {
      return std::nullopt;
    }
    Entry e = std::move(queue_.front());
    queue_.pop_front();
    lck.unlock();
    cv_.notify_all();
    if (e.error)
    {
      std::rethrow_exception(e.error);
    }
    return e;
  }

 private:
  void run()
  {
    for (;;)
    {
      {
        std::unique_lock<std::mutex> lck(mtx_);
        cv_.wait(lck, [this]() { return stop_ || queue_.size() < depth_; });
        if (stop_)
        {
          return;
        }
      }
      std::optional<Entry> e;
      try
      {
        e = reader_.next();
      }
      catch (...)
      {
        e.emplace();
        e->error = std::current_exception();
      }
      const bool done = !e || e->error;
      {
        std::lock_guard<std::mutex> lck(mtx_);
        if (e)
        {
          queue_.push_back(std::move(*e));
        }
        finished_ = done;
      }
      cv_.notify_all();
      if (done)
      {
        return;
      }
    }
  }

  MergedReader&           reader_;
  const size_t            depth_;
  std::mutex              mtx_;
  std::condition_variable cv_;
  std::deque<Entry>       queue_;
  bool                    stop_     = false;
  bool                    finished_ = false;
  std::thread             thread_;  // last: starts after the rest
};

double steady_now()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

struct OfflineReplay::Impl
{
  explicit Impl(const Options& o) : opts(o), max_speed(o.max_speed)
  {
    if (!opts.pacing_now)
    {
      opts.pacing_now = &steady_now;
    }
    if (!opts.pacing_sleep)
    {
      opts.pacing_sleep = [](double dt)
      { std::this_thread::sleep_for(std::chrono::duration<double>(dt)); };
    }
  }

  struct Consumer
  {
    RawDataConsumer* consumer = nullptr;
    Selector         select;
  };

  Options                  opts;
  std::vector<SourceRange> sources;
  std::vector<Consumer>    consumers;
  /// Consumers implementing BusyStatusProvider and the extra providers, in
  /// registration order, without repetitions.
  std::vector<BusyStatusProvider*> providers;

  std::atomic_bool    stop_requested{false};
  std::atomic_bool    paused{false};
  std::atomic<double> max_speed{0};
  std::atomic_bool    running{false};

  std::atomic<size_t> stats_entries{0};
  std::atomic<size_t> stats_observations{0};
  std::atomic<double> stats_wall_time{0};

  // Pacing anchor: entry stamp `anchor_stamp` is due at wall time `anchor_wall`.
  bool                    anchored     = false;
  double                  anchor_wall  = 0;
  double                  anchor_speed = 0;
  mrpt::Clock::time_point anchor_stamp;

  void add_provider(BusyStatusProvider* p)
  {
    if (p && std::find(providers.begin(), providers.end(), p) == providers.end())
    {
      providers.push_back(p);
    }
  }

  /// Waits, if paused, until resumed. Returns true if it waited.
  bool wait_while_paused() const
  {
    bool waited = false;
    while (paused && !stop_requested)
    {
      waited = true;
      std::this_thread::sleep_for(opts.busy_poll_period);
    }
    return waited;
  }

  /// Waits until the entry with this stamp is due, in short sleeps so that a
  /// stop, a pause or a speed change takes effect meanwhile. `prev` is the stamp
  /// of the previous entry, if any: re-anchoring (first entry, speed change,
  /// resume) keeps the time gap from it. Returns false if a stop was requested.
  bool pace(
      const mrpt::Clock::time_point& stamp, const std::optional<mrpt::Clock::time_point>& prev,
      bool resumed)
  {
    // Longest single sleep [s]:
    constexpr double kMaxSleep = 0.2;

    for (;;)
    {
      if (stop_requested)
      {
        return false;
      }
      if (wait_while_paused())
      {
        resumed = true;
        continue;
      }
      const double speed = max_speed;
      if (speed <= 0)
      {
        anchored = false;
        return true;
      }
      const double now = opts.pacing_now();
      if (!anchored || resumed || speed != anchor_speed)
      {
        anchored     = true;
        anchor_wall  = now;
        anchor_speed = speed;
        anchor_stamp = prev.value_or(stamp);
        resumed      = false;
      }
      const double due =
          anchor_wall + std::chrono::duration<double>(stamp - anchor_stamp).count() / speed;
      if (due <= now)
      {
        return true;
      }
      opts.pacing_sleep(std::min(due - now, kMaxSleep));
    }
  }
};

OfflineReplay::OfflineReplay() : OfflineReplay(Options()) {}

OfflineReplay::OfflineReplay(const Options& opts) : impl_(std::make_unique<Impl>(opts)) {}

OfflineReplay::~OfflineReplay() = default;

void OfflineReplay::add_source(std::shared_ptr<OfflineDatasetSource> src, size_t first, size_t last)
{
  ASSERT_(src);
  ASSERTMSG_(!impl_->running, "add_source() cannot be called while run() is active");
  SourceRange r;
  r.src  = std::move(src);
  r.next = first;
  r.last = last;
  impl_->sources.push_back(std::move(r));
}

void OfflineReplay::add_consumer(RawDataConsumer* consumer, Selector select)
{
  ASSERT_(consumer);
  ASSERTMSG_(!impl_->running, "add_consumer() cannot be called while run() is active");
  impl_->consumers.push_back({consumer, std::move(select)});
  impl_->add_provider(dynamic_cast<BusyStatusProvider*>(consumer));
}

void OfflineReplay::add_busy_provider(BusyStatusProvider* p)
{
  ASSERT_(p);
  ASSERTMSG_(!impl_->running, "add_busy_provider() cannot be called while run() is active");
  impl_->add_provider(p);
}

void OfflineReplay::request_stop() { impl_->stop_requested = true; }

void OfflineReplay::set_paused(bool paused) { impl_->paused = paused; }

bool OfflineReplay::paused() const { return impl_->paused; }

void OfflineReplay::set_max_speed(double speed) { impl_->max_speed = speed; }

OfflineReplay::Stats OfflineReplay::stats() const
{
  Stats s;
  s.entries      = impl_->stats_entries;
  s.observations = impl_->stats_observations;
  s.wall_time    = impl_->stats_wall_time;
  return s;
}

void OfflineReplay::wait_until_idle() const
{
  auto& d = *impl_;
  // A provider polled as idle may get work from one polled later, which then
  // becomes idle itself. With work flowing one way only, N passes in a row
  // that find all N providers idle rule that out, in any registration order.
  const size_t passesNeeded = std::max<size_t>(1, d.providers.size());
  size_t       idlePasses   = 0;
  while (idlePasses < passesNeeded)
  {
    if (d.stop_requested)
    {
      return;
    }
    const bool anyBusy = std::any_of(
        d.providers.begin(), d.providers.end(),
        [](const BusyStatusProvider* p) { return p->isBusy(); });
    if (anyBusy)
    {
      idlePasses = 0;
      std::this_thread::sleep_for(d.opts.busy_poll_period);
    }
    else
    {
      idlePasses++;
    }
  }
}

void OfflineReplay::run()
{
  auto& d = *impl_;
  ASSERTMSG_(!d.running.exchange(true), "run() is already active");

  const double tStart = steady_now();

  // Resets "running" and records the run time, also on exceptions:
  struct OnExit
  {
    Impl&  d;
    double tStart;
    ~OnExit()
    {
      d.stats_wall_time = steady_now() - tStart;
      d.running         = false;
    }
  } onExit{d, tStart};

  d.stats_entries      = 0;
  d.stats_observations = 0;

  if (d.stop_requested)
  {
    return;  // without touching the sources
  }

  // The ranges, clamped to the current dataset sizes:
  std::vector<SourceRange> ranges     = d.sources;
  size_t                   totalSteps = 0;
  for (auto& s : ranges)
  {
    s.last = std::min(s.last, s.src->datasetSize());
    s.next = std::min(s.next, s.last);
    totalSteps += s.last - s.next;
  }

  MergedReader               reader(std::move(ranges));
  std::unique_ptr<ReadAhead> readAhead;
  if (d.opts.read_ahead_depth > 0)
  {
    readAhead = std::make_unique<ReadAhead>(reader, d.opts.read_ahead_depth);
  }

  const auto nextEntry = [&]() -> std::optional<Entry>
  { return readAhead ? readAhead->next() : reader.next(); };

  d.anchored = false;
  std::optional<mrpt::Clock::time_point> prevStamp;

  for (size_t step = 0; !d.stop_requested; step++)
  {
    auto e = nextEntry();
    if (!e)
    {
      break;
    }

    ReplayStep rs;
    rs.step         = step;
    rs.total_steps  = totalSteps;
    rs.source_index = e->source_index;
    rs.entry_index  = e->entry_index;
    rs.stamp        = e->stamp;
    rs.frame        = std::move(e->frame);

    const bool resumed = d.wait_while_paused();
    if (d.stop_requested)
    {
      break;
    }
    // Entries before the first stamp of their source are not paced:
    if (e->stamped)
    {
      if (!d.pace(rs.stamp, prevStamp, resumed))
      {
        break;
      }
      prevStamp = rs.stamp;
    }

    if (on_entry)
    {
      on_entry(rs);
    }

    for (const auto& c : d.consumers)
    {
      if (c.select)
      {
        for (const auto& o : c.select(*rs.frame))
        {
          if (o)
          {
            c.consumer->onNewObservation(o);
            d.stats_observations++;
          }
        }
      }
      else
      {
        for (const auto& o : *rs.frame)
        {
          if (o)
          {
            c.consumer->onNewObservation(o);
            d.stats_observations++;
          }
        }
      }
    }
    d.stats_entries++;

    wait_until_idle();
    if (d.stop_requested)
    {
      break;
    }

    if (after_step && !after_step(rs))
    {
      break;
    }
  }

  // No reads past this point:
  readAhead.reset();

  if (d.stop_requested)
  {
    return;
  }

  if (on_end_of_input)
  {
    on_end_of_input();
  }
  else
  {
    // A provider flushed early may get input from one flushed later, so the
    // round is repeated, once per provider: with work flowing one way only, the
    // last round finds nothing left, in any registration order.
    for (size_t round = 0; round < d.providers.size(); round++)
    {
      for (auto* p : d.providers)
      {
        if (d.stop_requested)
        {
          return;
        }
        p->onEndOfInput();
        wait_until_idle();
      }
    }
  }
}

OfflineReplay::Selector select_first_of_classes(
    std::vector<const mrpt::rtti::TRuntimeClassId*> classes)
{
  return [classes = std::move(classes)](const mrpt::obs::CSensoryFrame& sf)
  {
    std::vector<mrpt::obs::CObservation::ConstPtr> out;
    for (const auto* cls : classes)
    {
      for (const auto& o : sf)
      {
        if (o && o->GetRuntimeClass()->derivedFrom(cls))
        {
          out.push_back(o);
          return out;
        }
      }
    }
    return out;
  };
}

}  // namespace mola
