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
 * @file   test-mola_metric_maps_memory.cpp
 * @brief  Memory that the maps hold: it must not grow with the distance traveled,
 *         and working buffers are released when they should be
 * @author Jose Luis Blanco Claraco
 * @date   Dec 26, 2026
 */

#include <mrpt/core/exceptions.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <new>
#include <vector>

#include "../src/IncrementalKDTree.h"

#if defined(MOLA_METRIC_MAPS_HAS_VOXEL_STATS_MAP)
#include <mola_metric_maps/VoxelStatsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/poses/CPose3D.h>
#endif

// The global operator new is replaced, also for the library, to know how much of the
// memory it gave is still in use.
namespace
{
std::atomic<int64_t> liveBytes{0};

/// The size of each allocation is stored before it, keeping its alignment.
std::size_t headerSize(std::size_t alignment)
{
  return std::max({alignment, alignof(std::max_align_t), sizeof(std::size_t)});
}

/// Returns null if there is no memory.
void* tryAllocate(std::size_t n, std::size_t alignment) noexcept
{
  const std::size_t header = headerSize(alignment);
  // aligned_alloc() only takes multiples of the alignment:
  const std::size_t total = header + (n + header - 1) / header * header;
  auto*             base  = static_cast<char*>(std::aligned_alloc(header, total));
  if (base == nullptr)
  {
    return nullptr;
  }
  *reinterpret_cast<std::size_t*>(base) = n;
  liveBytes += static_cast<int64_t>(n);
  return base + header;
}

void* allocate(std::size_t n, std::size_t alignment)
{
  void* p = tryAllocate(n, alignment);
  if (p == nullptr)
  {
    throw std::bad_alloc();
  }
  return p;
}

void release(void* p, std::size_t alignment) noexcept
{
  if (p == nullptr)
  {
    return;
  }
  char* base = static_cast<char*>(p) - headerSize(alignment);
  liveBytes -= static_cast<int64_t>(*reinterpret_cast<std::size_t*>(base));
  std::free(base);
}

using nothrow_t = std::nothrow_t;
using align_t   = std::align_val_t;

std::size_t toSize(align_t a) { return static_cast<std::size_t>(a); }
}  // namespace

void* operator new(std::size_t n) { return allocate(n, 1); }
void* operator new[](std::size_t n) { return allocate(n, 1); }
void* operator new(std::size_t n, align_t a) { return allocate(n, toSize(a)); }
void* operator new[](std::size_t n, align_t a) { return allocate(n, toSize(a)); }

// Also these ones, or those of a sanitizer would be used, whose memory has no size before it:
void* operator new(std::size_t n, const nothrow_t&) noexcept { return tryAllocate(n, 1); }
void* operator new[](std::size_t n, const nothrow_t&) noexcept { return tryAllocate(n, 1); }
void* operator new(std::size_t n, align_t a, const nothrow_t&) noexcept
{
  return tryAllocate(n, toSize(a));
}
void* operator new[](std::size_t n, align_t a, const nothrow_t&) noexcept
{
  return tryAllocate(n, toSize(a));
}
void operator delete(void* p, const nothrow_t&) noexcept { release(p, 1); }
void operator delete[](void* p, const nothrow_t&) noexcept { release(p, 1); }
void operator delete(void* p, align_t a, const nothrow_t&) noexcept { release(p, toSize(a)); }
void operator delete[](void* p, align_t a, const nothrow_t&) noexcept { release(p, toSize(a)); }

void operator delete(void* p) noexcept { release(p, 1); }
void operator delete[](void* p) noexcept { release(p, 1); }
void operator delete(void* p, std::size_t) noexcept { release(p, 1); }
void operator delete[](void* p, std::size_t) noexcept { release(p, 1); }
void operator delete(void* p, align_t a) noexcept { release(p, toSize(a)); }
void operator delete[](void* p, align_t a) noexcept { release(p, toSize(a)); }
void operator delete(void* p, std::size_t, align_t a) noexcept { release(p, toSize(a)); }
void operator delete[](void* p, std::size_t, align_t a) noexcept { release(p, toSize(a)); }

namespace
{
using mola::internal::IncrementalKDTree;

std::unique_ptr<IncrementalKDTree> createVoxelIndex()
{
  IncrementalKDTree::Params params;
  params.type       = IncrementalKDTree::Type::VoxelHash;
  params.voxel_size = 1.0f;
  return IncrementalKDTree::Create(params);
}

/// Not if a tool like valgrind has put its own functions in place of the ones above.
bool isMemoryCounted()
{
  const int64_t before = liveBytes;
  const auto    index  = createVoxelIndex();
  return liveBytes > before;
}

// -------------------------------------------------------------------------
enum class Removal : uint8_t
{
  Trim = 0,
  PointByPoint
};

// A window that travels for a long time, and never comes back: the index must use
// again what the points left behind had taken.
void test_voxel_index_of_a_moving_window(Removal removal)
{
  // The window holds the last two places. In each one, every point is alone in its
  // voxel and in its group of voxels:
  constexpr int      POINTS_PER_AXIS = 10;
  constexpr uint32_t PLACE_POINTS    = POINTS_PER_AXIS * POINTS_PER_AXIS * POINTS_PER_AXIS;
  constexpr float    SPACING         = 8.0f;
  constexpr float    PLACE_SIZE      = SPACING * POINTS_PER_AXIS;
  constexpr int      WARM_UP         = 10;
  constexpr int      STEPS           = 200;

  const int64_t start = liveBytes;

  std::vector<float> xs(2 * PLACE_POINTS);
  std::vector<float> ys(2 * PLACE_POINTS);
  std::vector<float> zs(2 * PLACE_POINTS);

  const auto index = createVoxelIndex();
  index->setPointBuffers(xs.data(), ys.data(), zs.data(), xs.size());

  int64_t afterWarmUp = 0;
  for (int step = 0; step < STEPS; step++)
  {
    // The points of the place before the last one leave:
    const uint32_t first = (step % 2) * PLACE_POINTS;
    if (step >= 2)
    {
      if (removal == Removal::Trim)
      {
        const float lastX    = PLACE_SIZE * static_cast<float>(step - 1);
        const float minBox[] = {lastX - 1.0f, -1.0f, -1.0f};
        const float maxBox[] = {lastX + PLACE_SIZE - 1.0f, PLACE_SIZE, PLACE_SIZE};
        index->keepOnlyPointsInsideBox(minBox, maxBox);
      }
      else
      {
        for (uint32_t i = first; i < first + PLACE_POINTS; i++)
        {
          index->removePoint(i);
        }
      }
      ASSERT_EQUAL_(index->size(), PLACE_POINTS);
      ASSERT_EQUAL_(index->acquireRemovedPoints().size(), PLACE_POINTS);
    }

    // And their slots are used again in a new one:
    for (uint32_t i = 0; i < PLACE_POINTS; i++)
    {
      const int n = static_cast<int>(i);

      xs[first + i] = PLACE_SIZE * static_cast<float>(step) +
                      SPACING * static_cast<float>(n % POINTS_PER_AXIS) + 0.5f;
      ys[first + i] = SPACING * static_cast<float>(n / POINTS_PER_AXIS % POINTS_PER_AXIS) + 0.5f;
      zs[first + i] = SPACING * static_cast<float>(n / POINTS_PER_AXIS / POINTS_PER_AXIS) + 0.5f;
    }
    index->addPoints(first, first + PLACE_POINTS - 1);

    if (step == WARM_UP)
    {
      afterWarmUp = liveBytes - start;
    }
  }
  const int64_t atTheEnd = liveBytes - start;

  std::cout << "[voxel index, " << (removal == Removal::Trim ? "trims" : "point by point")
            << "] bytes after " << WARM_UP << " steps: " << afterWarmUp << ", after " << STEPS
            << ": " << atTheEnd << "\n";
  ASSERT_GT_(afterWarmUp, 0);
  ASSERT_LT_(atTheEnd, 2 * afterWarmUp);
}

#if defined(MOLA_METRIC_MAPS_HAS_VOXEL_STATS_MAP)
constexpr int64_t MEGABYTE = 1000000;

// -------------------------------------------------------------------------
/// Inserts a scan with one point in each of `side` x `side` cells.
void insertScan(mola::VoxelStatsMap& map, int side)
{
  const float                  size = map.voxelSize();
  mrpt::maps::CSimplePointsMap scan;
  scan.reserve(static_cast<std::size_t>(side) * static_cast<std::size_t>(side));
  for (int i = 0; i < side; i++)
  {
    for (int j = 0; j < side; j++)
    {
      scan.insertPointFast(
          (static_cast<float>(i) + 0.5f) * size, (static_cast<float>(j) + 0.5f) * size, 0.1f);
    }
  }
  map.insertScan(scan, mrpt::poses::CPose3D::Identity(), {0, 0, 0});
}

/// What a map holds besides its contents, once used: its memory, less that of a copy.
int64_t workingMemoryAfter(const std::function<void(mola::VoxelStatsMap&)>& use)
{
  const int64_t start = liveBytes;
  const auto    map   = std::make_unique<mola::VoxelStatsMap>(0.5f);
  use(*map);
  const int64_t withMap  = liveBytes;
  const auto    copy     = std::make_unique<mola::VoxelStatsMap>(*map);
  const int64_t withBoth = liveBytes;
  return (withMap - start) - (withBoth - withMap);
}

// The working memory of a scan is kept for the next one, but not if it is too large, nor
// in a map without contents.
void test_working_memory_of_voxel_stats_map()
{
  constexpr int USUAL = 200;  // 40000 cells
  constexpr int LARGE = 300;  // 90000 cells, above the limit

  const auto afterUsual = workingMemoryAfter([](auto& m) { insertScan(m, USUAL); });
  const auto afterLarge = workingMemoryAfter([](auto& m) { insertScan(m, LARGE); });
  const auto afterBoth  = workingMemoryAfter(
      [](auto& m)
      {
        insertScan(m, LARGE);
        insertScan(m, USUAL);
      });
  const auto afterClear = workingMemoryAfter(
      [](auto& m)
      {
        insertScan(m, USUAL);
        m.clear();
      });
  std::cout << "[VoxelStatsMap] working bytes kept after a usual scan: " << afterUsual
            << ", a large one: " << afterLarge << ", both: " << afterBoth
            << ", clear(): " << afterClear << "\n";

  ASSERT_GT_(afterUsual, MEGABYTE);
  ASSERT_LT_(afterUsual, 12 * MEGABYTE);
  ASSERT_LT_(afterLarge, MEGABYTE);
  ASSERT_LT_(afterBoth, 12 * MEGABYTE);
  ASSERT_LT_(afterClear, MEGABYTE);
}
#endif
}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
  try
  {
    if (!isMemoryCounted())
    {
      std::cout << "Skipped: the allocations cannot be counted.\n";
      return 0;
    }
    test_voxel_index_of_a_moving_window(Removal::Trim);
    test_voxel_index_of_a_moving_window(Removal::PointByPoint);
#if defined(MOLA_METRIC_MAPS_HAS_VOXEL_STATS_MAP)
    test_working_memory_of_voxel_stats_map();
#endif
    std::cout << "All tests passed.\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << e.what() << "\n";
    return 1;
  }
}
