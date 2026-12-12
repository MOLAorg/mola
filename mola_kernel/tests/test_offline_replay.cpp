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
 * @file   test_offline_replay.cpp
 * @brief  Unit tests for mola::OfflineReplay and mola::BusyStatusProvider
 * @author Jose Luis Blanco Claraco
 * @date   Dec 11, 2026
 */

#include <mola_kernel/interfaces/BusyStatusProvider.h>
#include <mola_kernel/interfaces/FilterBase.h>
#include <mola_kernel/utils/OfflineReplay.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/obs/CObservationComment.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationPointCloud.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <future>
#include <iostream>
#include <map>
#include <mutex>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace
{
using namespace std::chrono_literals;
using mrpt::obs::CObservation;

mrpt::Clock::time_point stamp_of(double t) { return mrpt::Clock::fromDouble(1e9 + t); }

// An observation that records which thread loaded it.
class TestObs : public mrpt::obs::CObservationComment
{
 public:
  TestObs(double t, const std::string& label)
  {
    timestamp   = stamp_of(t);
    sensorLabel = label;
  }

  mutable std::mutex      mtx;
  mutable std::thread::id loaded_by;
  mutable int             loads = 0;

 protected:
  void load_impl() const override
  {
    // Like an external file that is missing:
    if (sensorLabel.rfind("bad", 0) == 0)
    {
      THROW_EXCEPTION("Simulated load error");
    }
    std::lock_guard<std::mutex> lck(mtx);
    loaded_by = std::this_thread::get_id();
    loads++;
  }
};

using EntrySpec = std::vector<std::pair<double, std::string>>;  // (stamp, label)

// In-memory dataset. Entries are created once, so their loads can be checked.
class FakeSource : public mola::OfflineDatasetSource
{
 public:
  explicit FakeSource(const std::vector<EntrySpec>& entries)
  {
    for (const auto& e : entries)
    {
      auto sf = mrpt::obs::CSensoryFrame::Create();
      for (const auto& [t, label] : e)
      {
        auto o = std::make_shared<TestObs>(t, label);
        obs_.push_back(o);
        sf->insert(o);
      }
      frames_.push_back(sf);
    }
  }

  size_t datasetSize() const override
  {
    size_calls_++;
    return frames_.size();
  }

  mrpt::obs::CSensoryFrame::Ptr datasetGetObservations(size_t i) const override
  {
    reads_++;
    {
      std::lock_guard<std::mutex> lck(mtx_);
      read_threads_.insert(std::this_thread::get_id());
    }
    if (throw_at_ && i == *throw_at_)
    {
      THROW_EXCEPTION("Simulated read error");
    }
    return frames_.at(i);
  }

  std::set<std::thread::id> read_threads() const
  {
    std::lock_guard<std::mutex> lck(mtx_);
    return read_threads_;
  }

  std::vector<std::shared_ptr<TestObs>>      obs_;
  std::vector<mrpt::obs::CSensoryFrame::Ptr> frames_;
  mutable std::atomic<size_t>                reads_{0};
  mutable std::atomic<size_t>                size_calls_{0};
  std::optional<size_t>                      throw_at_;
  mutable std::mutex                         mtx_;
  mutable std::set<std::thread::id>          read_threads_;
};

// Thread-safe event log.
class Recorder
{
 public:
  void add(const std::string& s)
  {
    std::lock_guard<std::mutex> lck(mtx_);
    log_.push_back(s);
  }
  std::vector<std::string> get() const
  {
    std::lock_guard<std::mutex> lck(mtx_);
    return log_;
  }

 private:
  mutable std::mutex       mtx_;
  std::vector<std::string> log_;
};

class SyncConsumer : public mola::RawDataConsumer
{
 public:
  SyncConsumer(std::string name, Recorder& r) : name_(std::move(name)), r_(r) {}

  void onNewObservation(const CObservation::ConstPtr& o) override
  {
    if (throw_at_label_ == o->sensorLabel)
    {
      THROW_EXCEPTION("Simulated consumer error");
    }
    if (delay_.count() > 0)
    {
      std::this_thread::sleep_for(delay_);
    }
    r_.add(name_ + ":" + o->sensorLabel);
  }

  std::string               throw_at_label_;
  std::chrono::milliseconds delay_{0};

 private:
  std::string name_;
  Recorder&   r_;
};

// Processes its input on a worker thread with random delays. Tasks queued by
// the consumer itself and by others (forward()).
class AsyncWorker : public mola::BusyStatusProvider
{
 public:
  AsyncWorker(std::string name, Recorder& r)
      : name_(std::move(name)), r_(r), rng_(std::random_device{}()), thread_([this]() { run(); })
  {
  }
  ~AsyncWorker() override
  {
    {
      std::lock_guard<std::mutex> lck(mtx_);
      stop_ = true;
    }
    cv_.notify_all();
    thread_.join();
  }
  AsyncWorker(const AsyncWorker&)            = delete;
  AsyncWorker& operator=(const AsyncWorker&) = delete;
  AsyncWorker(AsyncWorker&&)                 = delete;
  AsyncWorker& operator=(AsyncWorker&&)      = delete;

  bool isBusy() const override { return pending_ > 0; }

  void forward(const std::string& item)
  {
    pending_++;
    {
      std::lock_guard<std::mutex> lck(mtx_);
      queue_.push_back(item);
    }
    cv_.notify_all();
  }

  int max_in_flight() const { return max_in_flight_; }

  /// Called on the worker thread, after each item (for chained workers).
  std::function<void(const std::string&)> on_done;

 private:
  void run()
  {
    for (;;)
    {
      std::string item;
      int         delayUs = 0;
      {
        std::unique_lock<std::mutex> lck(mtx_);
        cv_.wait(lck, [this]() { return stop_ || !queue_.empty(); });
        if (stop_)
        {
          return;
        }
        item = queue_.front();
        queue_.pop_front();
        delayUs = std::uniform_int_distribution<int>(0, 300)(rng_);
      }
      max_in_flight_ = std::max(max_in_flight_.load(), pending_.load());
      r_.add(name_ + ":start:" + item);
      std::this_thread::sleep_for(std::chrono::microseconds(delayUs));
      r_.add(name_ + ":end:" + item);
      if (on_done)
      {
        on_done(item);
      }
      pending_--;
    }
  }

  std::string             name_;
  Recorder&               r_;
  std::mt19937            rng_;
  std::mutex              mtx_;
  std::condition_variable cv_;
  std::deque<std::string> queue_;
  bool                    stop_ = false;
  std::atomic_int         pending_{0};
  std::atomic_int         max_in_flight_{0};
  std::thread             thread_;  // last
};

class AsyncConsumer : public mola::RawDataConsumer, public AsyncWorker
{
 public:
  AsyncConsumer(const std::string& name, Recorder& r) : AsyncWorker(name, r) {}
  void onNewObservation(const CObservation::ConstPtr& o) override { forward(o->sensorLabel); }
};

// Holds every "scan" until an observation with a later stamp arrives (a scan
// waiting for IMU coverage), then processes it on its worker. Parked scans do
// not count as busy.
class ParkingConsumer : public mola::RawDataConsumer, public AsyncWorker
{
 public:
  ParkingConsumer(const std::string& name, Recorder& r) : AsyncWorker(name, r) {}

  void onNewObservation(const CObservation::ConstPtr& o) override
  {
    std::lock_guard<std::mutex> lck(parked_mtx_);
    while (!parked_.empty() && parked_.front()->timestamp < o->timestamp)
    {
      forward(parked_.front()->sensorLabel);
      parked_.pop_front();
    }
    if (o->sensorLabel.rfind("scan", 0) == 0)
    {
      parked_.push_back(o);
    }
  }

  void onEndOfInput() override
  {
    std::lock_guard<std::mutex> lck(parked_mtx_);
    end_of_input_calls++;
    while (!parked_.empty())
    {
      forward(parked_.front()->sensorLabel);
      parked_.pop_front();
    }
  }

  size_t parked() const
  {
    std::lock_guard<std::mutex> lck(parked_mtx_);
    return parked_.size();
  }

  int end_of_input_calls = 0;

 private:
  mutable std::mutex                 parked_mtx_;
  std::deque<CObservation::ConstPtr> parked_;
};

// Fails the test if `f` does not finish in time (a deadlock).
void run_with_timeout(const std::function<void()>& f, std::chrono::seconds timeout = 20s)
{
  auto fut = std::async(std::launch::async, f);
  if (fut.wait_for(timeout) != std::future_status::ready)
  {
    std::cerr << "Timeout: deadlock?\n";
    std::abort();
  }
  fut.get();
}

std::vector<EntrySpec> simple_entries(size_t n, size_t obsPerEntry = 1)
{
  std::vector<EntrySpec> v;
  for (size_t i = 0; i < n; i++)
  {
    EntrySpec e;
    for (size_t k = 0; k < obsPerEntry; k++)
    {
      e.emplace_back(
          0.1 * static_cast<double>(i), "o" + std::to_string(i) + "_" + std::to_string(k));
    }
    v.push_back(e);
  }
  return v;
}

void test_single_source()
{
  for (const size_t depth : {0UL, 1UL, 16UL})
  {
    Recorder                     r;
    auto                         src = std::make_shared<FakeSource>(simple_entries(20, 2));
    SyncConsumer                 a("A", r);
    mola::OfflineReplay::Options opts;
    opts.read_ahead_depth = depth;
    mola::OfflineReplay replay(opts);
    replay.add_source(src);
    replay.add_consumer(&a);
    std::vector<size_t> steps;
    replay.on_entry = [&](const mola::ReplayStep& s)
    {
      ASSERT_EQUAL_(s.total_steps, 20UL);
      ASSERT_EQUAL_(s.source_index, 0UL);
      ASSERT_EQUAL_(s.step, s.entry_index);
      ASSERT_(s.frame);
      steps.push_back(s.step);
    };
    run_with_timeout([&]() { replay.run(); });

    const auto log = r.get();
    ASSERT_EQUAL_(log.size(), 40UL);
    for (size_t i = 0; i < 20; i++)
    {
      ASSERT_EQUAL_(steps.at(i), i);
      ASSERT_EQUAL_(log.at(2 * i), "A:o" + std::to_string(i) + "_0");
      ASSERT_EQUAL_(log.at(2 * i + 1), "A:o" + std::to_string(i) + "_1");
    }
    ASSERT_EQUAL_(replay.stats().entries, 20UL);
    ASSERT_EQUAL_(replay.stats().observations, 40UL);
    // Each observation was loaded exactly once:
    for (const auto& o : src->obs_)
    {
      ASSERT_EQUAL_(o->loads, 1);
    }
  }

  // A sub-range:
  Recorder            r;
  auto                src = std::make_shared<FakeSource>(simple_entries(10));
  SyncConsumer        a("A", r);
  mola::OfflineReplay replay;
  replay.add_source(src, 3, 6);
  replay.add_consumer(&a);
  replay.run();
  const std::vector<std::string> expected = {"A:o3_0", "A:o4_0", "A:o5_0"};
  ASSERT_(r.get() == expected);
}

void test_consumer_order()
{
  Recorder            r;
  auto                src = std::make_shared<FakeSource>(simple_entries(2, 2));
  SyncConsumer        a("A", r);
  SyncConsumer        b("B", r);
  mola::OfflineReplay replay;
  replay.add_source(src);
  replay.add_consumer(&b);
  replay.add_consumer(&a);
  replay.run();
  const std::vector<std::string> expected = {"B:o0_0", "B:o0_1", "A:o0_0", "A:o0_1",
                                             "B:o1_0", "B:o1_1", "A:o1_0", "A:o1_1"};
  ASSERT_(r.get() == expected);
}

void test_selectors()
{
  // Custom selector, in reverse frame order, plus the default one:
  {
    Recorder            r;
    auto                src = std::make_shared<FakeSource>(simple_entries(2, 3));
    SyncConsumer        a("A", r);
    SyncConsumer        b("B", r);
    mola::OfflineReplay replay;
    replay.add_source(src);
    replay.add_consumer(&a);
    replay.add_consumer(
        &b,
        [](const mrpt::obs::CSensoryFrame& sf)
        {
          std::vector<CObservation::ConstPtr> v;
          v.push_back(sf.getObservationByIndex(2));
          v.push_back(sf.getObservationByIndex(0));
          return v;
        });
    replay.run();
    const std::vector<std::string> expected = {"A:o0_0", "A:o0_1", "A:o0_2", "B:o0_2", "B:o0_0",
                                               "A:o1_0", "A:o1_1", "A:o1_2", "B:o1_2", "B:o1_0"};
    ASSERT_(r.get() == expected);
  }

  // select_first_of_classes: class priority, then frame order; derived classes match.
  {
    const auto sel = mola::select_first_of_classes(
        {CLASS_ID(mrpt::obs::CObservationPointCloud), CLASS_ID(mrpt::obs::CObservationIMU)});

    auto imu1 = mrpt::obs::CObservationIMU::Create();
    auto imu2 = mrpt::obs::CObservationIMU::Create();
    auto pc   = mrpt::obs::CObservationPointCloud::Create();
    auto cmt  = mrpt::obs::CObservationComment::Create();

    mrpt::obs::CSensoryFrame sf1;
    sf1.insert(imu1);
    sf1.insert(cmt);
    sf1.insert(pc);
    sf1.insert(imu2);
    auto v = sel(sf1);
    ASSERT_EQUAL_(v.size(), 1UL);
    ASSERT_(v[0] == pc);

    mrpt::obs::CSensoryFrame sf2;
    sf2.insert(cmt);
    sf2.insert(imu1);
    sf2.insert(imu2);
    v = sel(sf2);
    ASSERT_EQUAL_(v.size(), 1UL);
    ASSERT_(v[0] == imu1);

    mrpt::obs::CSensoryFrame sf3;
    sf3.insert(cmt);
    ASSERT_(sel(sf3).empty());

    // Base class: matches anything
    const auto selAny = mola::select_first_of_classes({CLASS_ID(mrpt::obs::CObservation)});
    v                 = selAny(sf2);
    ASSERT_EQUAL_(v.size(), 1UL);
    ASSERT_(v[0] == cmt);
  }
}

void test_merge()
{
  const auto run_merge = [](const std::vector<std::shared_ptr<FakeSource>>& srcs)
  {
    mola::OfflineReplay replay;
    for (const auto& s : srcs)
    {
      replay.add_source(s);
    }
    std::vector<std::string> order;
    replay.on_entry = [&](const mola::ReplayStep& s) {
      order.push_back("s" + std::to_string(s.source_index) + "e" + std::to_string(s.entry_index));
    };
    replay.run();
    return order;
  };

  // Ties: source index first.
  {
    auto s0 = std::make_shared<FakeSource>(
        std::vector<EntrySpec>{{{0.0, "a"}}, {{1.0, "b"}}, {{2.0, "c"}}});
    auto s1 = std::make_shared<FakeSource>(
        std::vector<EntrySpec>{{{0.5, "d"}}, {{1.0, "e"}}, {{1.5, "f"}}});
    const std::vector<std::string> expected = {"s0e0", "s1e0", "s0e1", "s1e1", "s1e2", "s0e2"};
    ASSERT_(run_merge({s0, s1}) == expected);
  }
  // The entry stamp is its earliest observation; an empty entry keeps its
  // source's previous stamp.
  {
    auto s0 = std::make_shared<FakeSource>(
        std::vector<EntrySpec>{{{0.0, "a"}}, {}, {{3.0, "b"}, {1.2, "c"}}});
    auto s1 = std::make_shared<FakeSource>(std::vector<EntrySpec>{{{0.5, "d"}}, {{1.1, "e"}}});
    const std::vector<std::string> expected = {"s0e0", "s0e1", "s1e0", "s1e1", "s0e2"};
    ASSERT_(run_merge({s0, s1}) == expected);
  }
  // Non-monotonic source: replayed in its own order.
  {
    auto s0 = std::make_shared<FakeSource>(
        std::vector<EntrySpec>{{{0.0, "a"}}, {{2.0, "b"}}, {{1.0, "c"}}, {{3.0, "d"}}});
    auto s1 = std::make_shared<FakeSource>(std::vector<EntrySpec>{{{1.5, "e"}}});
    const std::vector<std::string> expected = {"s0e0", "s1e0", "s0e1", "s0e2", "s0e3"};
    ASSERT_(run_merge({s0, s1}) == expected);
  }
}

void test_quiescence()
{
  Recorder            r;
  auto                src = std::make_shared<FakeSource>(simple_entries(50));
  AsyncConsumer       c("C", r);
  mola::OfflineReplay replay;
  replay.add_source(src);
  replay.add_consumer(&c);
  size_t violations = 0;
  replay.on_entry   = [&](const mola::ReplayStep&)
  {
    if (c.isBusy())
    {
      violations++;
    }
  };
  replay.after_step = [&](const mola::ReplayStep&)
  {
    if (c.isBusy())
    {
      violations++;
    }
    return true;
  };
  run_with_timeout([&]() { replay.run(); });
  ASSERT_EQUAL_(violations, 0UL);
  ASSERT_EQUAL_(c.max_in_flight(), 1);
  ASSERT_EQUAL_(r.get().size(), 100UL);
}

void test_transitive()
{
  Recorder    r;
  auto        src = std::make_shared<FakeSource>(simple_entries(30));
  AsyncWorker b("B", r);

  // A: synchronous, forwards its input to B.
  class Forwarder : public mola::RawDataConsumer
  {
   public:
    explicit Forwarder(AsyncWorker& w) : w_(w) {}
    void onNewObservation(const CObservation::ConstPtr& o) override { w_.forward(o->sensorLabel); }

   private:
    AsyncWorker& w_;
  } a(b);

  mola::OfflineReplay replay;
  replay.add_source(src);
  replay.add_consumer(&a);
  replay.add_busy_provider(&b);
  size_t violations = 0;
  replay.on_entry   = [&](const mola::ReplayStep&)
  {
    if (b.isBusy())
    {
      violations++;
    }
  };
  run_with_timeout([&]() { replay.run(); });
  ASSERT_EQUAL_(violations, 0UL);
  ASSERT_EQUAL_(b.max_in_flight(), 1);
}

void test_no_deadlock_parking()
{
  Recorder r;
  // Scans and IMU readings interleaved; the last scan has no later IMU.
  std::vector<EntrySpec> entries;
  for (int i = 0; i < 10; i++)
  {
    entries.push_back({{0.1 * i, "imu" + std::to_string(i)}});
    entries.push_back({{0.1 * i + 0.05, "scan" + std::to_string(i)}});
  }
  auto                src = std::make_shared<FakeSource>(entries);
  ParkingConsumer     p("P", r);
  mola::OfflineReplay replay;
  replay.add_source(src);
  replay.add_consumer(&p);
  size_t busyWhileParked = 0;
  replay.after_step      = [&](const mola::ReplayStep&)
  {
    if (p.parked() > 0 && p.isBusy())
    {
      busyWhileParked++;
    }
    return true;
  };
  run_with_timeout([&]() { replay.run(); });
  ASSERT_EQUAL_(busyWhileParked, 0UL);
  ASSERT_EQUAL_(p.end_of_input_calls, 1);
  ASSERT_EQUAL_(p.parked(), 0UL);
  ASSERT_(!p.isBusy());
  // All 10 scans processed, in order:
  std::vector<std::string> ends;
  for (const auto& s : r.get())
  {
    if (s.rfind("P:end:", 0) == 0)
    {
      ends.push_back(s.substr(6));
    }
  }
  ASSERT_EQUAL_(ends.size(), 10UL);
  for (int i = 0; i < 10; i++)
  {
    ASSERT_EQUAL_(ends.at(i), "scan" + std::to_string(i));
  }
}

void test_end_of_input()
{
  // Default: every provider in registration order, waiting after each, in as
  // many rounds as providers (here 2; the repeated one is ignored).
  {
    Recorder r;
    auto     src =
        std::make_shared<FakeSource>(std::vector<EntrySpec>{{{0.0, "scanA"}}, {{0.1, "scanB"}}});
    ParkingConsumer     p1("P1", r);
    ParkingConsumer     p2("P2", r);
    mola::OfflineReplay replay;
    replay.add_source(src);
    replay.add_consumer(&p2);
    replay.add_consumer(&p1);
    replay.add_busy_provider(&p2);  // repeated: ignored
    run_with_timeout([&]() { replay.run(); });
    ASSERT_EQUAL_(p1.end_of_input_calls, 2);
    ASSERT_EQUAL_(p2.end_of_input_calls, 2);
    ASSERT_(!p1.isBusy() && !p2.isBusy());
    // P2's last scan was fully processed before P1 got its end of input:
    const auto log      = r.get();
    const auto posP2End = std::find(log.begin(), log.end(), "P2:end:scanB");
    const auto posP1Beg = std::find(log.begin(), log.end(), "P1:start:scanB");
    ASSERT_(posP2End != log.end() && posP1Beg != log.end());
    ASSERT_(posP2End < posP1Beg);
  }
  // A custom hook replaces the default:
  {
    Recorder        r;
    auto            src = std::make_shared<FakeSource>(std::vector<EntrySpec>{{{0.0, "scanA"}}});
    ParkingConsumer p("P", r);
    mola::OfflineReplay replay;
    replay.add_source(src);
    replay.add_consumer(&p);
    int customCalls        = 0;
    replay.on_end_of_input = [&]() { customCalls++; };
    replay.run();
    ASSERT_EQUAL_(customCalls, 1);
    ASSERT_EQUAL_(p.end_of_input_calls, 0);
    ASSERT_EQUAL_(p.parked(), 1UL);
  }
}

void test_stop()
{
  // after_step returning false: the input ends there, end of input still runs.
  {
    Recorder            r;
    auto                src = std::make_shared<FakeSource>(simple_entries(100));
    ParkingConsumer     p("P", r);
    mola::OfflineReplay replay;
    replay.add_source(src);
    replay.add_consumer(&p);
    replay.after_step = [](const mola::ReplayStep& s) { return s.step < 3; };
    run_with_timeout([&]() { replay.run(); });
    ASSERT_EQUAL_(replay.stats().entries, 4UL);
    ASSERT_EQUAL_(p.end_of_input_calls, 1);
    const auto reads = src->reads_.load();
    std::this_thread::sleep_for(20ms);
    ASSERT_EQUAL_(src->reads_.load(), reads);  // the read-ahead thread is gone
  }
  // request_stop() from another thread: no end of input.
  {
    Recorder     r;
    auto         src = std::make_shared<FakeSource>(simple_entries(1000));
    SyncConsumer a("A", r);
    a.delay_ = 1ms;
    ParkingConsumer     p("P", r);
    mola::OfflineReplay replay;
    replay.add_source(src);
    replay.add_consumer(&a);
    replay.add_consumer(&p);
    // The stop comes from another thread, after the first delivery:
    std::atomic_bool firstDelivered{false};
    std::atomic_bool stopRequested{false};
    replay.after_step = [&](const mola::ReplayStep& s)
    {
      if (s.step == 0)
      {
        firstDelivered = true;
        while (!stopRequested)
        {
          std::this_thread::sleep_for(1ms);
        }
      }
      return true;
    };
    run_with_timeout(
        [&]()
        {
          std::thread t(
              [&]()
              {
                while (!firstDelivered)
                {
                  std::this_thread::sleep_for(1ms);
                }
                replay.request_stop();
                stopRequested = true;
              });
          replay.run();
          t.join();
        });
    ASSERT_(replay.stats().entries > 0);
    ASSERT_(replay.stats().entries < 1000);
    ASSERT_EQUAL_(p.end_of_input_calls, 0);
    const auto reads = src->reads_.load();
    std::this_thread::sleep_for(20ms);
    ASSERT_EQUAL_(src->reads_.load(), reads);
  }
  // A stop requested before run(): the sources are not even asked their size.
  {
    auto                src = std::make_shared<FakeSource>(simple_entries(10));
    mola::OfflineReplay replay;
    replay.add_source(src);
    replay.request_stop();
    replay.run();
    ASSERT_EQUAL_(replay.stats().entries, 0UL);
    std::this_thread::sleep_for(20ms);
    ASSERT_EQUAL_(src->size_calls_.load(), 0UL);
    ASSERT_EQUAL_(src->reads_.load(), 0UL);
  }
  // A stop during the end of input: no further onEndOfInput() calls.
  {
    struct StopOnEnd : public mola::BusyStatusProvider
    {
      mola::OfflineReplay* replay = nullptr;
      int                  calls  = 0;
      bool                 isBusy() const override { return false; }
      void                 onEndOfInput() override
      {
        calls++;
        if (replay)
        {
          replay->request_stop();
        }
      }
    };
    auto                src = std::make_shared<FakeSource>(simple_entries(3));
    mola::OfflineReplay replay;
    StopOnEnd           first;
    StopOnEnd           second;
    first.replay = &replay;
    replay.add_source(src);
    replay.add_busy_provider(&first);
    replay.add_busy_provider(&second);
    run_with_timeout([&]() { replay.run(); });
    ASSERT_EQUAL_(first.calls, 1);
    ASSERT_EQUAL_(second.calls, 0);
  }
  // Stats are those of the last run:
  {
    auto                src = std::make_shared<FakeSource>(simple_entries(5));
    mola::OfflineReplay replay;
    replay.add_source(src);
    replay.run();
    replay.run();
    ASSERT_EQUAL_(replay.stats().entries, 5UL);
  }
}

void test_read_ahead()
{
  std::vector<std::vector<std::string>> sequences;
  for (const size_t depth : {0UL, 1UL, 16UL})
  {
    Recorder                     r;
    auto                         src = std::make_shared<FakeSource>(simple_entries(40, 2));
    SyncConsumer                 a("A", r);
    AsyncConsumer                c("C", r);
    mola::OfflineReplay::Options opts;
    opts.read_ahead_depth = depth;
    mola::OfflineReplay replay(opts);
    replay.add_source(src);
    replay.add_consumer(&a);
    replay.add_consumer(&c);
    const auto caller = std::this_thread::get_id();
    replay.run();

    const auto readers = src->read_threads();
    ASSERT_EQUAL_(readers.size(), 1UL);
    for (const auto& o : src->obs_)
    {
      ASSERT_EQUAL_(o->loads, 1);
      if (depth == 0)
      {
        ASSERT_(o->loaded_by == caller);
      }
      else
      {
        ASSERT_(o->loaded_by != caller);
        ASSERT_(o->loaded_by == *readers.begin());
      }
    }
    sequences.push_back(r.get());
  }
  ASSERT_(sequences[0] == sequences[1]);
  ASSERT_(sequences[0] == sequences[2]);
}

void test_pacing()
{
  const std::vector<EntrySpec> entries = {{{0.0, "a"}}, {{0.1, "b"}}, {{0.25, "c"}}, {{0.3, "d"}}};

  const auto run_paced = [&](double speed, size_t& sleeps)
  {
    double                       fakeNow = 100.0;
    mola::OfflineReplay::Options opts;
    opts.max_speed    = speed;
    opts.pacing_now   = [&]() { return fakeNow; };
    opts.pacing_sleep = [&](double dt)
    {
      ASSERT_(dt > 0);
      sleeps++;
      fakeNow += dt;
    };
    mola::OfflineReplay replay(opts);
    replay.add_source(std::make_shared<FakeSource>(entries));
    std::vector<double> times;
    replay.on_entry = [&](const mola::ReplayStep&)
    {
      times.push_back(fakeNow - 100.0);
      fakeNow += 0.001;  // processing time
    };
    replay.run();
    return times;
  };

  size_t sleeps = 0;
  auto   t      = run_paced(1.0, sleeps);
  ASSERT_EQUAL_(t.size(), 4UL);
  ASSERT_NEAR_(t[0], 0.0, 1e-9);
  ASSERT_NEAR_(t[1], 0.1, 1e-6);
  ASSERT_NEAR_(t[2], 0.25, 1e-6);
  ASSERT_NEAR_(t[3], 0.3, 1e-6);
  ASSERT_EQUAL_(sleeps, 3UL);

  sleeps = 0;
  t      = run_paced(10.0, sleeps);
  ASSERT_NEAR_(t[1], 0.01, 1e-6);
  ASSERT_NEAR_(t[2], 0.025, 1e-6);
  ASSERT_NEAR_(t[3], 0.03, 1e-6);

  sleeps = 0;
  t      = run_paced(0.0, sleeps);
  ASSERT_EQUAL_(sleeps, 0UL);
  ASSERT_NEAR_(t[3], 0.003, 1e-9);

  // Entries before the first stamp are not paced, and do not become the origin:
  {
    double                       fakeNow = 100.0;
    mola::OfflineReplay::Options opts;
    opts.max_speed    = 1.0;
    opts.pacing_now   = [&]() { return fakeNow; };
    opts.pacing_sleep = [&](double dt) { fakeNow += dt; };
    mola::OfflineReplay replay(opts);
    replay.add_source(
        std::make_shared<FakeSource>(std::vector<EntrySpec>{{}, {{0.0, "a"}}, {{0.1, "b"}}}));
    std::vector<double> times;
    replay.on_entry = [&](const mola::ReplayStep&) { times.push_back(fakeNow - 100.0); };
    replay.run();
    ASSERT_EQUAL_(times.size(), 3UL);
    ASSERT_NEAR_(times[1], 0.0, 1e-9);
    ASSERT_NEAR_(times[2], 0.1, 1e-6);
  }

  // A long wait is made of short sleeps, and a stop ends it:
  {
    double                       fakeNow = 100.0;
    mola::OfflineReplay*         running = nullptr;
    size_t                       nSleeps = 0;
    mola::OfflineReplay::Options opts;
    opts.max_speed    = 1.0;
    opts.pacing_now   = [&]() { return fakeNow; };
    opts.pacing_sleep = [&](double dt)
    {
      ASSERT_(dt <= 0.2 + 1e-9);
      fakeNow += dt;
      if (++nSleeps == 3)
      {
        running->request_stop();
      }
    };
    mola::OfflineReplay replay(opts);
    running = &replay;
    replay.add_source(
        std::make_shared<FakeSource>(std::vector<EntrySpec>{{{0.0, "a"}}, {{60.0, "b"}}}));
    size_t delivered = 0;
    replay.on_entry  = [&](const mola::ReplayStep&) { delivered++; };
    replay.run();
    ASSERT_EQUAL_(delivered, 1UL);
    ASSERT_EQUAL_(nSleeps, 3UL);
  }
}

void test_pause()
{
  Recorder            r;
  auto                src = std::make_shared<FakeSource>(simple_entries(10));
  SyncConsumer        a("A", r);
  mola::OfflineReplay replay;
  replay.add_source(src);
  replay.add_consumer(&a);
  replay.set_paused(true);
  ASSERT_(replay.paused());
  run_with_timeout(
      [&]()
      {
        std::thread t([&]() { replay.run(); });
        std::this_thread::sleep_for(50ms);
        ASSERT_EQUAL_(replay.stats().entries, 0UL);
        ASSERT_(r.get().empty());
        replay.set_paused(false);
        t.join();
      });
  ASSERT_EQUAL_(replay.stats().entries, 10UL);
}

void test_exceptions()
{
  // From a consumer:
  {
    Recorder     r;
    auto         src = std::make_shared<FakeSource>(simple_entries(100));
    SyncConsumer a("A", r);
    a.throw_at_label_ = "o5_0";
    mola::OfflineReplay replay;
    replay.add_source(src);
    replay.add_consumer(&a);
    bool thrown = false;
    try
    {
      replay.run();
    }
    catch (const std::exception&)
    {
      thrown = true;
    }
    ASSERT_(thrown);
    ASSERT_EQUAL_(r.get().size(), 5UL);
    const auto reads = src->reads_.load();
    std::this_thread::sleep_for(20ms);
    ASSERT_EQUAL_(src->reads_.load(), reads);
  }
  // From a source: the entries before it are delivered.
  for (const size_t depth : {0UL, 4UL})
  {
    Recorder r;
    auto     src   = std::make_shared<FakeSource>(simple_entries(20));
    src->throw_at_ = 7;
    SyncConsumer                 a("A", r);
    mola::OfflineReplay::Options opts;
    opts.read_ahead_depth = depth;
    mola::OfflineReplay replay(opts);
    replay.add_source(src);
    replay.add_consumer(&a);
    bool thrown = false;
    try
    {
      replay.run();
    }
    catch (const std::exception&)
    {
      thrown = true;
    }
    ASSERT_(thrown);
    // Every entry before the failing one is delivered:
    ASSERT_EQUAL_(r.get().size(), 7UL);
  }
}

// Work handed from one provider to another registered BEFORE it: the idle
// check and the end of input must not depend on the registration order.
void test_handoff_order()
{
  // Downstream: busy for a few polls once it gets work.
  struct Downstream : public mola::BusyStatusProvider
  {
    mutable std::atomic<int> busy_polls{0};
    int                      parked        = 0;
    int                      processed     = 0;
    int                      end_of_inputs = 0;
    bool                     isBusy() const override
    {
      if (busy_polls > 0)
      {
        busy_polls--;
        return true;
      }
      return false;
    }
    void onEndOfInput() override
    {
      end_of_inputs++;
      processed += std::exchange(parked, 0);
    }
  };
  // Upstream: hands its work over right when it is polled (the worst moment:
  // after the downstream module was polled idle), and holds one input back
  // until the end of input, which it then passes on (parked downstream).
  struct Upstream : public mola::BusyStatusProvider
  {
    Downstream*  down = nullptr;
    mutable bool work = true;
    bool         held = true;
    bool         isBusy() const override
    {
      if (work)
      {
        work             = false;
        down->busy_polls = 3;
      }
      return false;
    }
    void onEndOfInput() override
    {
      if (held)
      {
        held = false;
        down->parked++;
      }
    }
  };

  Downstream down;
  Upstream   up;
  up.down = &down;
  mola::OfflineReplay replay;
  replay.add_busy_provider(&down);  // downstream first
  replay.add_busy_provider(&up);
  replay.wait_until_idle();
  ASSERT_EQUAL_(down.busy_polls.load(), 0);  // its work was waited for

  replay.add_source(std::make_shared<FakeSource>(simple_entries(2)));
  run_with_timeout([&]() { replay.run(); });
  ASSERT_EQUAL_(down.parked, 0);  // flushed in a later round
  ASSERT_EQUAL_(down.processed, 1);
  ASSERT_EQUAL_(down.end_of_inputs, 2);
}

// An observation that cannot be loaded does not stop the replay: it is
// delivered unloaded, and only a consumer using it would see the error.
void test_load_errors()
{
  Recorder r;
  auto     src = std::make_shared<FakeSource>(
      std::vector<EntrySpec>{{{0.0, "a"}, {0.0, "bad_image"}}, {{0.1, "b"}}});
  SyncConsumer        c("C", r);
  mola::OfflineReplay replay;
  replay.add_source(src);
  replay.add_consumer(
      &c, mola::select_first_of_classes({CLASS_ID(mrpt::obs::CObservationComment)}));
  run_with_timeout([&]() { replay.run(); });
  ASSERT_EQUAL_(replay.stats().entries, 2UL);
  ASSERT_EQUAL_(src->obs_.at(0)->loads, 1);
  ASSERT_EQUAL_(src->obs_.at(1)->loads, 0);
  ASSERT_EQUAL_(src->obs_.at(2)->loads, 1);
}

// A filter (FilterBase) between the replay and a consumer: its worker thread
// forwards each entry before the replay moves on to the next one.
void test_filter()
{
  class SlowFilter : public mola::FilterBase
  {
   public:
    mrpt::rtti::CObject* clone() const override { return nullptr; }

    CObservation::Ptr doFilter(const CObservation::ConstPtr& o) override
    {
      std::this_thread::sleep_for(2ms);
      return std::const_pointer_cast<CObservation>(o);
    }

   protected:
    void initialize_rds([[maybe_unused]] const mola::Yaml& cfg) override {}
  };

  Recorder     r;
  SyncConsumer out("OUT", r);
  SlowFilter   filter;
  filter.attachToDataConsumer(out);

  mola::OfflineReplay replay;
  replay.add_source(std::make_shared<FakeSource>(simple_entries(10)));
  replay.add_consumer(&filter);
  size_t lagging    = 0;
  replay.after_step = [&](const mola::ReplayStep& s)
  {
    if (r.get().size() != s.step + 1)
    {
      lagging++;
    }
    return true;
  };
  run_with_timeout([&]() { replay.run(); });
  ASSERT_EQUAL_(r.get().size(), 10UL);
  ASSERT_EQUAL_(lagging, 0UL);
  ASSERT_(!filter.isBusy());
}

void test_determinism()
{
  const auto run_once = []()
  {
    Recorder               r;
    std::vector<EntrySpec> entries;
    for (int i = 0; i < 30; i++)
    {
      entries.push_back({{0.1 * i, "imu" + std::to_string(i)}});
      entries.push_back({{0.1 * i + 0.05, "scan" + std::to_string(i)}, {0.1 * i + 0.06, "x"}});
    }
    auto            src = std::make_shared<FakeSource>(entries);
    SyncConsumer    s("S", r);
    AsyncConsumer   c("C", r);
    ParkingConsumer p("P", r);
    AsyncWorker     chained("W", r);
    c.on_done = [&](const std::string& item) { chained.forward(item); };
    mola::OfflineReplay replay;
    replay.add_source(src);
    replay.add_consumer(&c);
    replay.add_consumer(&p);
    replay.add_consumer(&s);
    replay.add_busy_provider(&chained);
    run_with_timeout([&]() { replay.run(); });
    // Threads interleave in the shared log: compare each module's own events.
    std::map<std::string, std::vector<std::string>> perModule;
    for (const auto& ev : r.get())
    {
      perModule[ev.substr(0, ev.find(':'))].push_back(ev);
    }
    return perModule;
  };
  const auto a = run_once();
  const auto b = run_once();
  ASSERT_EQUAL_(a.size(), 4UL);
  ASSERT_(a == b);
}

}  // namespace

int main()
{
  try
  {
    test_single_source();
    test_consumer_order();
    test_selectors();
    test_merge();
    test_quiescence();
    test_transitive();
    test_no_deadlock_parking();
    test_end_of_input();
    test_stop();
    test_read_ahead();
    test_pacing();
    test_pause();
    test_exceptions();
    test_handoff_order();
    test_load_errors();
    test_filter();
    test_determinism();
    std::cout << "All tests passed.\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << mrpt::exception_to_str(e) << "\n";
    return 1;
  }
}
