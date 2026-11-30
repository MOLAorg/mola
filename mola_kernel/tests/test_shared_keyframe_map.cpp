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
 * @file   test_shared_keyframe_map.cpp
 * @brief  Unit tests for the optional read access of SharedKeyframeMap
 * @author Jose Luis Blanco Claraco
 * @date   Nov 30, 2026
 */

#include <mola_kernel/interfaces/SharedKeyframeMap.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/obs/CObservationComment.h>

#include <iostream>
#include <map>
#include <mutex>
#include <set>
#include <vector>

namespace
{
// A sink without read access: the default
class SinkOnly : public mola::SharedKeyframeMap
{
 public:
  std::optional<KeyFrameID> requestInsertKeyframe(const KeyframeInsertRequest&) override
  {
    return 0;
  }
};

// A sink with read access: keyframes in a vector, poses changed by "solves"
class SinkWithSnapshot : public mola::SharedKeyframeMap
{
 public:
  std::optional<KeyFrameID> requestInsertKeyframe(const KeyframeInsertRequest& req) override
  {
    std::lock_guard<std::mutex> lck(mtx_);
    kfs_.push_back(req);
    return kfs_.size() - 1;
  }

  void solve(const mrpt::poses::CPose3D& shift)
  {
    std::lock_guard<std::mutex> lck(mtx_);
    for (auto& kf : kfs_)
    {
      kf.pose_in_source.mean = shift + kf.pose_in_source.mean;
    }
    revision_++;
  }

  std::optional<KeyframeMapSnapshot> keyframe_map_snapshot(KeyFrameID firstId) const override
  {
    std::lock_guard<std::mutex> lck(mtx_);
    KeyframeMapSnapshot         s;
    s.poses_revision = revision_;
    s.first_id       = firstId;
    for (std::size_t i = 0; i < kfs_.size(); i++)
    {
      s.poses.push_back(kfs_[i].pose_in_source.mean);
      s.timestamps.push_back(kfs_[i].timestamp);
      if (i >= firstId)
      {
        s.observations.push_back(kfs_[i].observations);
      }
    }
    s.map_file = "map.simplemap";
    return s;
  }

  bool set_keyframe_metadata(
      const std::string& key, const std::map<KeyFrameID, mrpt::containers::yaml>& values,
      bool lastValues) override
  {
    std::lock_guard<std::mutex> lck(mtx_);
    for (const auto& [id, v] : values)
    {
      if (v.isNullNode())
      {
        metadata_[id].erase(key);
      }
      else
      {
        metadata_[id][key] = v;
      }
    }
    if (lastValues)
    {
      last_.insert(key);
    }
    return true;
  }

  mutable std::mutex                                                  mtx_;
  std::vector<KeyframeInsertRequest>                                  kfs_;
  std::uint64_t                                                       revision_ = 0;
  std::map<KeyFrameID, std::map<std::string, mrpt::containers::yaml>> metadata_;
  std::set<std::string>                                               last_;
};

mola::SharedKeyframeMap::KeyframeInsertRequest request(double x, double t)
{
  mola::SharedKeyframeMap::KeyframeInsertRequest req;
  req.timestamp           = mrpt::Clock::fromDouble(t);
  req.source_frame_id     = "odom_kf";
  req.pose_in_source.mean = mrpt::poses::CPose3D(x, 0, 0, 0, 0, 0);
  auto obs                = mrpt::obs::CObservationComment::Create();
  obs->text               = std::to_string(x);
  req.observations.insert(obs);
  return req;
}

void test_default_has_no_snapshot()
{
  SinkOnly sink;
  ASSERT_(!sink.keyframe_map_snapshot(0).has_value());
  ASSERT_(!sink.set_keyframe_metadata("place", {{0, mrpt::containers::yaml(1)}}, false));
}

void test_metadata()
{
  SinkWithSnapshot         sink;
  mola::SharedKeyframeMap& asInterface = sink;
  ASSERT_(asInterface.set_keyframe_metadata(
      "place", {{0, mrpt::containers::yaml(1)}, {1, mrpt::containers::yaml(2)}}, false));
  // Later values replace earlier ones, and a null one removes the key:
  ASSERT_(asInterface.set_keyframe_metadata(
      "place", {{0, mrpt::containers::yaml(5)}, {1, mrpt::containers::yaml()}}, false));
  ASSERT_EQUAL_(sink.metadata_.at(0).at("place").as<int>(), 5);
  ASSERT_EQUAL_(sink.metadata_.at(1).count("place"), 0UL);
  ASSERT_(sink.last_.empty());
  // The end of a writer, with no new values:
  ASSERT_(asInterface.set_keyframe_metadata("place", {}, true));
  ASSERT_EQUAL_(sink.last_.count("place"), 1UL);
}

void test_snapshot()
{
  SinkWithSnapshot sink;
  for (int k = 0; k < 5; k++)
  {
    sink.requestInsertKeyframe(request(k, 100.0 + k));
  }
  const mola::SharedKeyframeMap& asInterface = sink;

  const auto all = asInterface.keyframe_map_snapshot(0);
  ASSERT_(all.has_value());
  ASSERT_EQUAL_(all->poses.size(), 5UL);
  ASSERT_EQUAL_(all->timestamps.size(), 5UL);
  ASSERT_EQUAL_(all->observations.size(), 5UL);
  ASSERT_EQUAL_(all->poses_revision, 0UL);
  ASSERT_(!all->is_final);
  ASSERT_EQUAL_(all->map_file, std::string("map.simplemap"));

  // Only the new observations, and shared (shallow) copies:
  const auto tail = asInterface.keyframe_map_snapshot(3);
  ASSERT_EQUAL_(tail->first_id, 3UL);
  ASSERT_EQUAL_(tail->observations.size(), 2UL);
  ASSERT_EQUAL_(tail->poses.size(), 5UL);
  ASSERT_(
      tail->observations[0].getObservationByIndex(0) ==
      all->observations[3].getObservationByIndex(0));
  ASSERT_(asInterface.keyframe_map_snapshot(5)->observations.empty());

  // A solve changes the revision and the poses:
  sink.solve(mrpt::poses::CPose3D(0, 1, 0, 0, 0, 0));
  const auto after = asInterface.keyframe_map_snapshot(5);
  ASSERT_EQUAL_(after->poses_revision, 1UL);
  ASSERT_NEAR_(after->poses[2].y(), 1.0, 1e-12);
}

}  // namespace

int main()
{
  try
  {
    test_default_has_no_snapshot();
    test_snapshot();
    test_metadata();
    std::cout << "All tests passed.\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << mrpt::exception_to_str(e) << "\n";
    return 1;
  }
}
