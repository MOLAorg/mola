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
 * @file   test-mola_metric_maps_voxel_point_group.cpp
 * @brief  Distance scans over groups of points, against a sorted list of all distances
 * @author Jose Luis Blanco Claraco
 * @date   Dec 26, 2026
 */

#include <mrpt/core/cpu.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/random/RandomGenerators.h>

#include <algorithm>
#include <iostream>
#include <limits>
#include <utility>
#include <vector>

// Private header of the library:
#include "../src/VoxelPointGroup.h"

namespace
{
using mola::internal::KnnState;
using mola::internal::VoxelPointGroup;

auto& rng = mrpt::random::getRandomGenerator();

/// Few distinct values if `grid`, so that many distances are exactly equal.
float coordinate(bool grid)
{
  if (grid)
  {
    return 0.25f * static_cast<float>(rng.drawUniform64bit() % 7) - 0.75f;
  }
  return rng.drawUniform<float>(-1.0f, 1.0f);
}

/** The neighbors must be those of testing the points one by one in their order: the k closest ones
 *  within the bound, closest first, and equal distances in the order of the points. */
std::size_t testScan(mola::internal::scan_groups_t scan, const char* name)
{
  std::size_t equalDistances = 0;

  for (int trial = 0; trial < 50000; trial++)
  {
    const bool  grid   = trial % 2 == 0;
    const float q[3]   = {coordinate(grid), coordinate(grid), coordinate(grid)};
    const float bound  = rng.drawUniform<float>(0.05f, 5.0f);
    const auto  groups = 1 + rng.drawUniform64bit() % 12;

    KnnState s;
    s.k = trial % 3 == 0 ? 1 : 1 + rng.drawUniform64bit() % KnnState::MAX_K;
    s.reset(bound);

    std::vector<VoxelPointGroup>            g(groups);
    std::vector<std::pair<float, uint32_t>> expected;

    uint32_t slot = 0;
    for (auto& p : g)
    {
      const auto used = 1 + rng.drawUniform64bit() % VoxelPointGroup::SIZE;
      for (std::size_t i = 0; i < VoxelPointGroup::SIZE; i++)
      {
        constexpr float NO_POINT = std::numeric_limits<float>::quiet_NaN();

        p.slot[i] = slot++;
        p.x[i]    = i < used ? coordinate(grid) : NO_POINT;
        p.y[i]    = i < used ? coordinate(grid) : NO_POINT;
        p.z[i]    = i < used ? coordinate(grid) : NO_POINT;
        if (i >= used)
        {
          continue;
        }
        const float dx = p.x[i] - q[0];
        const float dy = p.y[i] - q[1];
        const float dz = p.z[i] - q[2];
        const float d2 = dx * dx + dy * dy + dz * dz;
        if (d2 < bound)
        {
          expected.emplace_back(d2, p.slot[i]);
        }
      }
    }
    std::stable_sort(
        expected.begin(), expected.end(),
        [](const auto& a, const auto& b) { return a.first < b.first; });

    for (std::size_t i = 1; i < expected.size(); i++)
    {
      equalDistances += expected[i].first == expected[i - 1].first ? 1 : 0;
    }
    expected.resize(std::min(expected.size(), s.k));

    // In two calls, as when the points come from two voxels:
    const std::size_t half = groups / 2;
    scan(g.data(), half, q, s);
    scan(g.data() + half, groups - half, q, s);

    ASSERT_EQUAL_(s.found, expected.size());
    for (std::size_t i = 0; i < expected.size(); i++)
    {
      // In processors with fused operations, the last digit depends on how the
      // compiler combined them:
      ASSERT_NEAR_(s.dists[KnnState::PADDING + i], expected[i].first, 1e-5f);
      if (grid || i == 0)
      {
        continue;
      }
      ASSERT_LE_(s.dists[KnnState::PADDING + i - 1], s.dists[KnnState::PADDING + i]);
    }
    if (grid)
    {
      // These coordinates have exact squared distances everywhere:
      for (std::size_t i = 0; i < expected.size(); i++)
      {
        ASSERT_EQUAL_(s.dists[KnnState::PADDING + i], expected[i].first);
        ASSERT_EQUAL_(s.slots[KnnState::PADDING + i], expected[i].second);
      }
    }
    const float expectedBound =
        expected.size() == s.k ? s.dists[KnnState::PADDING + s.k - 1] : bound;
    ASSERT_EQUAL_(s.bound, expectedBound);
  }
  std::cout << "[" << name << "] OK, with " << equalDistances << " equal distances\n";
  return equalDistances;
}
}  // namespace

int main()
{
  try
  {
    rng.randomize(1234);
    ASSERT_GT_(testScan(&mola::internal::scanGroups_generic, "generic"), 1000U);

#if defined(__x86_64__) || defined(_M_X64)
    if (mrpt::cpu::supports(mrpt::cpu::feature::AVX))
    {
      rng.randomize(1234);
      ASSERT_GT_(testScan(&mola::internal::scanGroups_avx, "AVX"), 1000U);
    }
#endif
  }
  catch (const std::exception& e)
  {
    std::cerr << mrpt::exception_to_str(e) << "\n";
    return 1;
  }
  return 0;
}
