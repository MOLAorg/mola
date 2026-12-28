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
 * @file   VoxelHashIndex.cpp
 * @brief  Exact nearest-neighbor index over a hashed voxel grid
 * @author Jose Luis Blanco Claraco
 * @date   Oct 24, 2026
 *
 * Every voxel keeps a contiguous copy of the coordinates of its points next to
 * their storage slots, so a query reads a few short arrays instead of chasing
 * one pointer per point down a tree. Queries are exact:
 * - the voxels around the query are visited in Chebyshev rings of growing
 *   radius, each one skipped, without even a hash lookup, when its box lies
 *   farther than the current k-th distance;
 * - the expansion stops as soon as no unvisited voxel can hold a closer point;
 * - a query far from the map, or with a radius covering a large part of it,
 *   would examine many empty cells before reaching the points: once the cells
 *   examined outnumber the occupied voxels, the query scans those instead,
 *   unless its radius does not even reach the bounding box of the map.
 *
 * Insertion and removal are O(1) per point and there are no rebuilds, so there
 * is no latency spike to hide in a background thread, and every result is a
 * deterministic function of the sequence of operations.
 */

#include "VoxelHashIndex.h"

#include <mola_metric_maps/index3d_t.h>
#include <mrpt/core/cpu.h>
#include <tsl/robin_map.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "VoxelPointGroup.h"

namespace
{
using mola::internal::IncrementalKDTree;
using mola::internal::KnnState;
using mola::internal::VoxelPointGroup;
using voxel_key_t = mola::index3d_t<int32_t>;

/** Points farther than this many voxels from the origin along any axis are not
 *  indexed (2^30 voxels: a million kilometers with 1 m voxels), so that no
 *  voxel arithmetic can overflow.
 */
constexpr double MAX_ABS_CELL = 1073741824.0;

/** A point is accepted when its squared distance, computed in float, is below
 *  the current bound, so a voxel whose exact distance lies a few float ulps
 *  beyond the bound may still hold an acceptable point: its lower bound is
 *  shrunk by this factor before pruning.
 */
constexpr double PRUNE_SHRINK = 1.0 - 1e-6;

mola::internal::scan_groups_t selectScanGroups()
{
#if defined(MOLA_METRIC_MAPS_HAS_AVX)
  if (mrpt::cpu::supports(mrpt::cpu::feature::AVX))
  {
    return &mola::internal::scanGroups_avx;
  }
#endif
  return &mola::internal::scanGroups_generic;
}

/// Voxels per side of a Block, and their log2.
constexpr int     BLOCK_BITS = 2;
constexpr int64_t BLOCK_SIDE = int64_t(1) << BLOCK_BITS;

/// Which voxels of a cubic block are occupied, and their position in the list
/// of voxels.
struct Block
{
  uint64_t                 occupied = 0;
  std::array<uint32_t, 64> voxel    = {};

  [[nodiscard]] bool isOccupied(unsigned bit) const { return ((occupied >> bit) & 1U) != 0; }
};

/// Stands for a block that was not looked up yet.
const Block UNKNOWN_BLOCK{};

class VoxelHashIndex : public IncrementalKDTree
{
 public:
  explicit VoxelHashIndex(float voxelSize)
      : size_(static_cast<double>(voxelSize)), slack_(1e-6 * static_cast<double>(voxelSize))
  {
    if (!(voxelSize > 0) || !std::isfinite(voxelSize))
    {
      throw std::invalid_argument(
          "VoxelHashIndex: the voxel size must be positive and finite, got " +
          std::to_string(voxelSize));
    }
  }

  void setPointBuffers(
      const float* xs, const float* ys, const float* zs, std::size_t count) override
  {
    xs_    = xs;
    ys_    = ys;
    zs_    = zs;
    count_ = count;
  }

  /// Costs only address space until it is used: these vectors are not touched
  /// past their size. That would not be so for the hash table, which is small.
  void reserve(std::size_t n) override
  {
    voxels_.reserve(n / 8);
    blocks_.reserve(n / 64);
  }

  void clear() override
  {
    voxels_.clear();
    freeVoxels_.clear();
    key2block_.clear();
    blocks_.clear();
    freeBlocks_.clear();
    removed_.clear();
    live_      = 0;
    hasPoints_ = false;
    markContentChanged();
  }

  void addPoint(uint32_t index) override
  {
    insertOne(index);
    markContentChanged();
  }

  void addPoints(uint32_t firstIndex, uint32_t lastIndex) override
  {
    for (uint32_t i = firstIndex; i <= lastIndex; i++)
    {
      insertOne(i);
      if (i == std::numeric_limits<uint32_t>::max())
      {
        break;
      }
    }
    markContentChanged();
  }

  void removePoint(uint32_t index) override
  {
    checkSlot(index);
    const float p[3] = {xs_[index], ys_[index], zs_[index]};
    int64_t     c[3];
    if (!cellOf(p, c))
    {
      return;  // never indexed
    }
    const auto it = key2block_.find(blockOf(keyOf(c)));
    if (it == key2block_.end())
    {
      return;
    }
    Block&         b   = blocks_[it->second];
    const unsigned bit = bitOf(c[0], c[1], c[2]);
    if (!b.isOccupied(bit))
    {
      return;
    }
    PointList& pts = voxels_[b.voxel[bit]].pts;
    for (std::size_t k = 0; k < pts.size(); k++)
    {
      if (pts.slot(k) != index)
      {
        continue;
      }
      pts.set(k, pts.get(pts.size() - 1));
      pts.truncate(pts.size() - 1);
      removed_.push_back(index);
      live_--;
      if (pts.empty())
      {
        dropVoxel(b, bit);
      }
      if (b.occupied == 0)
      {
        dropBlock(it);
      }
      markContentChanged();
      return;
    }
  }

  void keepOnlyPointsInsideBox(const float minCorner[3], const float maxCorner[3]) override
  {
    for (auto it = key2block_.begin(); it != key2block_.end();)
    {
      const int64_t firstVoxel[3] = {
          it->first.cx * BLOCK_SIDE, it->first.cy * BLOCK_SIDE, it->first.cz * BLOCK_SIDE};
      if (containmentIn(minCorner, maxCorner, firstVoxel, BLOCK_SIDE).allIn)
      {
        ++it;
        continue;
      }
      Block& b = blocks_[it->second];
      for (unsigned bit = 0; bit < b.voxel.size(); bit++)
      {
        if (!b.isOccupied(bit))
        {
          continue;
        }
        Voxel& v = voxels_[b.voxel[bit]];
        trimVoxel(v, minCorner, maxCorner);
        if (v.pts.empty())
        {
          dropVoxel(b, bit);
        }
      }
      it = b.occupied == 0 ? dropBlock(it) : std::next(it);
    }

    // Still a superset of the live points, as the interface asks:
    if (live_ == 0)
    {
      hasPoints_ = false;
    }
    else
    {
      int64_t cMin[3];
      int64_t cMax[3];
      for (int a = 0; a < 3; a++)
      {
        bbMin_[a] = std::max(bbMin_[a], minCorner[a]);
        bbMax_[a] = std::min(bbMax_[a], maxCorner[a]);
      }
      if (cellOf(bbMin_, cMin) && cellOf(bbMax_, cMax))
      {
        for (int a = 0; a < 3; a++)
        {
          cellMin_[a] = std::max(cellMin_[a], cMin[a]);
          cellMax_[a] = std::min(cellMax_[a], cMax[a]);
        }
      }
    }
    markContentChanged();
  }

  [[nodiscard]] std::vector<uint32_t> acquireRemovedPoints() override
  {
    std::vector<uint32_t> out;
    out.swap(removed_);
    return out;
  }

  void waitForPendingRebuilds() override {}

  void saveIndex([[maybe_unused]] std::ostream& stream) override
  {
    throw std::logic_error("VoxelHashIndex: only the k-d tree index can be serialized");
  }

  void loadIndex([[maybe_unused]] std::istream& stream) override
  {
    throw std::logic_error("VoxelHashIndex: only the k-d tree index can be serialized");
  }

  [[nodiscard]] std::size_t size() const override { return live_; }

  // Removal is immediate, so there are no tombstones:
  [[nodiscard]] std::size_t physicalSize() const override { return live_; }

  void snapshotLiveIndices(std::vector<uint32_t>& out) const override
  {
    out.reserve(out.size() + live_);
    for (const Voxel& v : voxels_)
    {
      for (std::size_t k = 0; k < v.pts.size(); k++)
      {
        out.push_back(v.pts.slot(k));
      }
    }
  }

  [[nodiscard]] bool boundingBox(float minCorner[3], float maxCorner[3]) const override
  {
    if (live_ == 0 || !hasPoints_)
    {
      return false;
    }
    for (int a = 0; a < 3; a++)
    {
      minCorner[a] = bbMin_[a];
      maxCorner[a] = bbMax_[a];
    }
    return true;
  }

  [[nodiscard]] std::size_t knnSearch(
      const float query[3], std::size_t k, uint32_t* outIndices, float* outDistsSqr) const override
  {
    return knn(query, k, std::numeric_limits<float>::infinity(), outIndices, outDistsSqr);
  }

  [[nodiscard]] std::size_t knnSearchWithinRadius(
      const float query[3], std::size_t k, float maxDistSqr, uint32_t* outIndices,
      float* outDistsSqr) const override
  {
    return knn(query, k, maxDistSqr, outIndices, outDistsSqr);
  }

  void radiusSearch(
      const float query[3], float radiusSqr, std::vector<Neighbor>& out) const override
  {
    if (live_ == 0 || !(radiusSqr > 0) || !isFinite(query))
    {
      return;
    }

    const std::size_t first = out.size();

    const auto visit = [&](const Voxel& v)
    {
      for (std::size_t k = 0; k < v.pts.size(); k++)
      {
        const Entry e  = v.pts.get(k);
        const float d2 = sqrDist(e, query);
        if (d2 < radiusSqr)
        {
          out.push_back({e.slot, d2});
        }
      }
    };
    const auto restart = [&]() { out.resize(first); };

    search(query, std::sqrt(static_cast<double>(radiusSqr)), radiusSqr, visit, restart);

    // Closest first, as nanoflann returns them:
    std::sort(
        out.begin() + static_cast<std::ptrdiff_t>(first), out.end(),
        [](const Neighbor& a, const Neighbor& b)
        { return a.dist_sqr < b.dist_sqr || (a.dist_sqr == b.dist_sqr && a.index < b.index); });
  }

  // As the one of the base class, but it stops at the first point found.
  [[nodiscard]] bool hasPointWithin(
      const float query[3], float radiusSqr, const float* slotValues, float maxValue) const override
  {
    if (live_ == 0 || !(radiusSqr > 0) || !isFinite(query))
    {
      return false;
    }

    constexpr float NOTHING_IS_REACHABLE = -1.0f;

    float      bound = radiusSqr;
    const auto visit = [&](const Voxel& v)
    {
      for (std::size_t k = 0; k < v.pts.size() && bound > 0; k++)
      {
        const Entry e = v.pts.get(k);
        if (sqrDist(e, query) < radiusSqr && slotValues[e.slot] <= maxValue)
        {
          bound = NOTHING_IS_REACHABLE;
        }
      }
    };
    search(query, std::sqrt(static_cast<double>(radiusSqr)), bound, visit, []() {});
    return bound == NOTHING_IS_REACHABLE;
  }

 private:
  struct Entry
  {
    float    x, y, z;
    uint32_t slot;
  };

  /// The points of a voxel, stored by groups.
  class PointList
  {
   public:
    [[nodiscard]] std::size_t size() const { return size_; }
    [[nodiscard]] bool        empty() const { return size_ == 0; }

    [[nodiscard]] const std::vector<VoxelPointGroup>& groups() const { return groups_; }

    [[nodiscard]] uint32_t slot(std::size_t i) const { return groups_[i / N].slot[i % N]; }

    [[nodiscard]] Entry get(std::size_t i) const
    {
      const VoxelPointGroup& g = groups_[i / N];
      const std::size_t      j = i % N;
      return {g.x[j], g.y[j], g.z[j], g.slot[j]};
    }

    void set(std::size_t i, const Entry& e)
    {
      VoxelPointGroup&  g = groups_[i / N];
      const std::size_t j = i % N;
      g.x[j]              = e.x;
      g.y[j]              = e.y;
      g.z[j]              = e.z;
      g.slot[j]           = e.slot;
    }

    void push_back(const Entry& e)
    {
      if (size_ % N == 0)
      {
        VoxelPointGroup& g = groups_.emplace_back();
        std::fill_n(g.x, N, NO_POINT);
        std::fill_n(g.y, N, NO_POINT);
        std::fill_n(g.z, N, NO_POINT);
        std::fill_n(g.slot, N, 0U);
      }
      set(size_++, e);
    }

    /// Drops the points from the n-th on.
    void truncate(std::size_t n)
    {
      groups_.resize((n + N - 1) / N);
      for (std::size_t i = n; i < std::min(size_, groups_.size() * N); i++)
      {
        set(i, {NO_POINT, NO_POINT, NO_POINT, 0});
      }
      size_ = n;
    }

   private:
    static constexpr std::size_t N        = VoxelPointGroup::SIZE;
    static constexpr float       NO_POINT = std::numeric_limits<float>::quiet_NaN();

    std::vector<VoxelPointGroup> groups_;
    std::size_t                  size_ = 0;
  };

  struct Voxel
  {
    voxel_key_t key;
    PointList   pts;
  };

  const mola::internal::scan_groups_t scanGroups_ = selectScanGroups();

  const double size_;
  /// Bucketing a point divides in double, so it can land in a voxel whose
  /// exact box misses it by far less than this; every voxel box is widened by
  /// it.
  const double slack_;

  const float* xs_    = nullptr;
  const float* ys_    = nullptr;
  const float* zs_    = nullptr;
  std::size_t  count_ = 0;

  std::vector<Voxel>    voxels_;
  std::vector<uint32_t> freeVoxels_;
  std::vector<uint32_t> removed_;
  std::size_t           live_ = 0;

  // The blocks with occupied voxels. Voxels are found through their blocks: those
  // around a query lie in a few of them, most of them empty in a sparse map, so
  // they are told with a few look-ups instead of one for each voxel.
  using blocks_table_t = tsl::robin_map<voxel_key_t, uint32_t, mola::index3d_hash<int32_t>>;

  blocks_table_t        key2block_;
  std::vector<Block>    blocks_;
  std::vector<uint32_t> freeBlocks_;

  static voxel_key_t blockOf(const voxel_key_t& k)
  {
    return {k.cx >> BLOCK_BITS, k.cy >> BLOCK_BITS, k.cz >> BLOCK_BITS};
  }

  /// Position of a voxel within its block.
  template <typename T>
  static unsigned bitOf(T cx, T cy, T cz)
  {
    constexpr T MASK = (T(1) << BLOCK_BITS) - 1;
    return static_cast<unsigned>(
        ((cx & MASK) << (2 * BLOCK_BITS)) | ((cy & MASK) << BLOCK_BITS) | (cz & MASK));
  }

  /// The block of a voxel, created if needed.
  Block& blockFor(const voxel_key_t& key)
  {
    const voxel_key_t blockKey = blockOf(key);
    if (const auto it = key2block_.find(blockKey); it != key2block_.end())
    {
      return blocks_[it->second];
    }
    // In this order, running out of memory never leaves a key without its block:
    if (freeBlocks_.empty())
    {
      blocks_.emplace_back();
      freeBlocks_.push_back(static_cast<uint32_t>(blocks_.size() - 1));
    }
    const uint32_t bi = freeBlocks_.back();
    key2block_.emplace(blockKey, bi);
    freeBlocks_.pop_back();
    return blocks_[bi];
  }

  /// Unlinks an emptied voxel; its storage, and the capacity of its point
  /// vector, are reused by the next new voxel.
  void dropVoxel(Block& b, unsigned bit)
  {
    b.occupied &= ~(uint64_t(1) << bit);
    voxels_[b.voxel[bit]].pts.truncate(0);
    freeVoxels_.push_back(b.voxel[bit]);
  }

  /// Unlinks a block without voxels. Returns the next one.
  blocks_table_t::iterator dropBlock(blocks_table_t::iterator it)
  {
    freeBlocks_.push_back(it->second);
    return key2block_.erase(it);
  }

  /// What the voxels alone tell about their points and a box: all of them are
  /// inside, all are outside, or each one must be checked.
  struct Containment
  {
    bool allIn  = true;
    bool allOut = false;
  };
  /// For the cube of `n` voxels per side whose first one is `c`.
  Containment containmentIn(
      const float minCorner[3], const float maxCorner[3], const int64_t c[3], int64_t n) const
  {
    Containment ret;
    for (int a = 0; a < 3; a++)
    {
      // Any point of a voxel lies within its box widened by the slack:
      const double lo = static_cast<double>(c[a]) * size_ - slack_;
      const double hi = static_cast<double>(c[a] + n) * size_ + slack_;
      ret.allIn       = ret.allIn && lo >= minCorner[a] && hi <= maxCorner[a];
      ret.allOut      = ret.allOut || hi < minCorner[a] || lo > maxCorner[a];
    }
    return ret;
  }

  /// Drops the points of a voxel out of a box.
  void trimVoxel(Voxel& v, const float minCorner[3], const float maxCorner[3])
  {
    const int64_t c[3]  = {v.key.cx, v.key.cy, v.key.cz};
    const auto    where = containmentIn(minCorner, maxCorner, c, 1);
    if (where.allIn)
    {
      return;
    }

    // Same rule as the k-d tree: keep minCorner <= p <= maxCorner.
    std::size_t kept = 0;
    for (std::size_t k = 0; k < v.pts.size(); k++)
    {
      const Entry e      = v.pts.get(k);
      const bool  inside = !where.allOut && e.x >= minCorner[0] && e.x <= maxCorner[0] &&
                          e.y >= minCorner[1] && e.y <= maxCorner[1] && e.z >= minCorner[2] &&
                          e.z <= maxCorner[2];
      if (inside)
      {
        v.pts.set(kept++, e);
      }
      else
      {
        removed_.push_back(e.slot);
        live_--;
      }
    }
    v.pts.truncate(kept);
  }

  /** The voxels near a query, given by their offset to the one that contains it:
   *  their distances, computed only once per axis, and their contents. */
  class Surroundings
  {
   public:
    /// Largest offset that can be asked for.
    static constexpr int64_t REACH = 4;

    Surroundings(const VoxelHashIndex& index, const double q[3], const int64_t c[3]) : index_(index)
    {
      for (std::size_t a = 0; a < 3; a++)
      {
        center_[a]     = c[a];
        q_[a]          = q[a];
        firstBlock_[a] = (c[a] - REACH) >> BLOCK_BITS;
      }
      blocks_.fill(&UNKNOWN_BLOCK);
    }

    /// To be called before asking for offsets of magnitude `r`, in ascending order.
    void prepareRing(int64_t r)
    {
      for (std::size_t a = 0; a < 3; a++)
      {
        sqrDist_[a][static_cast<std::size_t>(REACH - r)] =
            index_.axisDistSqr(q_[a], center_[a] - r);
        sqrDist_[a][static_cast<std::size_t>(REACH + r)] =
            index_.axisDistSqr(q_[a], center_[a] + r);
      }
    }

    /// Contribution of one axis to voxelDistSqr().
    [[nodiscard]] double axisDistSqr(std::size_t axis, int64_t offset) const
    {
      return sqrDist_[axis][static_cast<std::size_t>(offset + REACH)];
    }

    [[nodiscard]] const Voxel* find(int64_t dx, int64_t dy, int64_t dz)
    {
      const int64_t x = center_[0] + dx;
      const int64_t y = center_[1] + dy;
      const int64_t z = center_[2] + dz;

      const int64_t bx = x >> BLOCK_BITS;
      const int64_t by = y >> BLOCK_BITS;
      const int64_t bz = z >> BLOCK_BITS;

      const Block*& b = blocks_[static_cast<std::size_t>(
          SIDE * (SIDE * (bx - firstBlock_[0]) + (by - firstBlock_[1])) + (bz - firstBlock_[2]))];
      if (b == &UNKNOWN_BLOCK)
      {
        const auto it = index_.key2block_.find(
            {static_cast<int32_t>(bx), static_cast<int32_t>(by), static_cast<int32_t>(bz)});
        b = it == index_.key2block_.end() ? nullptr : &index_.blocks_[it->second];
      }
      if (b == nullptr)
      {
        return nullptr;
      }
      const unsigned bit = bitOf(x, y, z);
      return b->isOccupied(bit) ? &index_.voxels_[b->voxel[bit]] : nullptr;
    }

   private:
    /// Blocks per side holding all the voxels within reach.
    static constexpr int64_t SIDE = 3;
    static_assert(SIDE * BLOCK_SIDE >= 2 * REACH + BLOCK_SIDE);

    const VoxelHashIndex& index_;

    double  q_[3];
    int64_t center_[3];
    int64_t firstBlock_[3];
    double  sqrDist_[3][2 * REACH + 1];

    std::array<const Block*, SIDE * SIDE * SIDE> blocks_;
  };

  /// Conservative bounds of the points ever inserted, and of their voxels,
  /// since the last clear(), trimmed by keepOnlyPointsInsideBox():
  bool    hasPoints_  = false;
  float   bbMin_[3]   = {0, 0, 0};
  float   bbMax_[3]   = {0, 0, 0};
  int64_t cellMin_[3] = {0, 0, 0};
  int64_t cellMax_[3] = {0, 0, 0};

  /// The coordinates of a slot are read from the bound buffers.
  void checkSlot(uint32_t i) const
  {
    if (i >= count_)
    {
      throw std::out_of_range(
          "VoxelHashIndex: slot " + std::to_string(i) + " is past the " + std::to_string(count_) +
          " points of the bound buffers (missing setPointBuffers() call?)");
    }
  }

  static bool isFinite(const float p[3])
  {
    return std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]);
  }

  static float sqrDist(const Entry& e, const float q[3])
  {
    const float dx = e.x - q[0];
    const float dy = e.y - q[1];
    const float dz = e.z - q[2];
    return dx * dx + dy * dy + dz * dz;
  }

  /** Voxel of a point: voxel `i` spans `[i*size, (i+1)*size)` along each axis.
   *  \return false if the point cannot be indexed: non-finite, or farther than
   *  MAX_ABS_CELL voxels from the origin.
   */
  bool cellOf(const float p[3], int64_t c[3]) const
  {
    for (int a = 0; a < 3; a++)
    {
      const double v = std::floor(static_cast<double>(p[a]) / size_);
      if (!(std::abs(v) <= MAX_ABS_CELL))
      {
        return false;  // also rejects NaN
      }
      c[a] = static_cast<int64_t>(v);
    }
    return true;
  }

  static voxel_key_t keyOf(const int64_t c[3])
  {
    return {static_cast<int32_t>(c[0]), static_cast<int32_t>(c[1]), static_cast<int32_t>(c[2])};
  }

  const Voxel* findVoxel(const int64_t c[3]) const
  {
    for (int a = 0; a < 3; a++)
    {
      if (static_cast<double>(std::abs(c[a])) > MAX_ABS_CELL)
      {
        return nullptr;
      }
    }
    const auto it = key2block_.find(blockOf(keyOf(c)));
    if (it == key2block_.end())
    {
      return nullptr;
    }
    const Block&   b   = blocks_[it->second];
    const unsigned bit = bitOf(c[0], c[1], c[2]);
    return b.isOccupied(bit) ? &voxels_[b.voxel[bit]] : nullptr;
  }

  /// Lower bound of the squared distance from `q` to any point stored in voxel
  /// `c`: that to its box, widened by the slack.
  double voxelDistSqr(const double q[3], const int64_t c[3]) const
  {
    return axisDistSqr(q[0], c[0]) + axisDistSqr(q[1], c[1]) + axisDistSqr(q[2], c[2]);
  }

  /// The part of voxelDistSqr() due to one axis.
  double axisDistSqr(double q, int64_t c) const
  {
    const double lo = static_cast<double>(c) * size_ - slack_;
    const double hi = static_cast<double>(c + 1) * size_ + slack_;
    if (q < lo)
    {
      return (lo - q) * (lo - q);
    }
    if (q > hi)
    {
      return (q - hi) * (q - hi);
    }
    return 0;
  }

  /// Whether a voxel at (at least) squared distance `lowerBound2` may hold a
  /// point accepted by a bound `bound2`.
  static bool reachable(double lowerBound2, float bound2)
  {
    return lowerBound2 * PRUNE_SHRINK <= static_cast<double>(bound2);
  }

  void insertOne(uint32_t i)
  {
    checkSlot(i);
    const float p[3] = {xs_[i], ys_[i], zs_[i]};
    int64_t     c[3];
    if (!cellOf(p, c))
    {
      return;  // non-finite (e.g. a blanked free slot) or absurdly far
    }

    const voxel_key_t key = keyOf(c);
    Block&            b   = blockFor(key);
    const unsigned    bit = bitOf(key.cx, key.cy, key.cz);
    if (!b.isOccupied(bit))
    {
      if (!freeVoxels_.empty())
      {
        b.voxel[bit] = freeVoxels_.back();
        freeVoxels_.pop_back();
      }
      else
      {
        b.voxel[bit] = static_cast<uint32_t>(voxels_.size());
        voxels_.emplace_back();
      }
      voxels_[b.voxel[bit]].key = key;
      b.occupied |= uint64_t(1) << bit;
    }
    voxels_[b.voxel[bit]].pts.push_back({p[0], p[1], p[2], i});
    live_++;

    if (!hasPoints_)
    {
      for (int a = 0; a < 3; a++)
      {
        bbMin_[a] = bbMax_[a] = p[a];
        cellMin_[a] = cellMax_[a] = c[a];
      }
      hasPoints_ = true;
    }
    else
    {
      for (int a = 0; a < 3; a++)
      {
        bbMin_[a]   = std::min(bbMin_[a], p[a]);
        bbMax_[a]   = std::max(bbMax_[a], p[a]);
        cellMin_[a] = std::min(cellMin_[a], c[a]);
        cellMax_[a] = std::max(cellMax_[a], c[a]);
      }
    }
  }

  /// Cells a ring search may examine before a scan of the occupied voxels is
  /// cheaper.
  std::size_t cellBudget() const { return 64 + 4 * (voxels_.size() - freeVoxels_.size()); }

  /** Runs `visit` on every occupied voxel that may hold a point within
   *  `bound2` of the query (a bound `visit` may shrink as it goes), stopping
   *  early once no remaining voxel can: ring by ring around the query voxel,
   *  up to `radius` if finite, unless that would examine more cells than a
   *  scan of all occupied voxels, which is then done instead (after calling
   *  `restart`, which must undo whatever `visit` already recorded).
   */
  template <class VISIT, class RESTART>
  void search(
      const float q[3], double radius, const float& bound2, VISIT&& visit, RESTART&& restart) const
  {
    const double qd[3] = {q[0], q[1], q[2]};

    int64_t c[3];
    if (cellOf(q, c))
    {
      // Rings needed to reach the nearest occupied voxel, and to cover them all:
      int64_t reach = 0;
      int64_t cover = 0;
      for (int a = 0; a < 3; a++)
      {
        reach = std::max({reach, cellMin_[a] - c[a], c[a] - cellMax_[a]});
        cover = std::max({cover, c[a] - cellMin_[a], cellMax_[a] - c[a]});
      }
      if (std::isfinite(radius) && radius / size_ < MAX_ABS_CELL)
      {
        cover = std::min(cover, static_cast<int64_t>(std::ceil(radius / size_)) + 1);
      }
      // Every cell of the rings short of `reach` is examined in vain:
      const double side = 2.0 * static_cast<double>(reach) + 1.0;
      if (side * side * side <= static_cast<double>(cellBudget()))
      {
        if (visitRings(qd, c, cover, bound2, visit))
        {
          return;
        }
        restart();
      }
    }

    // A search radius may be too short to reach even the box of all the points:
    double toBox2 = 0;
    for (int a = 0; a < 3; a++)
    {
      const double d = std::max({0.0, bbMin_[a] - qd[a], qd[a] - bbMax_[a]});
      toBox2 += d * d;
    }
    if (!reachable(toBox2, bound2))
    {
      return;
    }
    for (const Voxel& v : voxels_)
    {
      if (v.pts.empty())
      {
        continue;
      }
      const int64_t vc[3] = {v.key.cx, v.key.cy, v.key.cz};
      if (reachable(voxelDistSqr(qd, vc), bound2))
      {
        visit(v);
      }
    }
  }

  /** The ring part of search(). Ring `r` is the shell of voxels at Chebyshev
   *  distance `r` from the query voxel `c`.
   *  \return false if it gave up after examining cellBudget() cells.
   */
  template <class VISIT>
  bool visitRings(
      const double q[3], const int64_t c[3], int64_t maxRing, const float& bound2,
      VISIT&& visit) const
  {
    const std::size_t budget   = cellBudget();
    std::size_t       examined = 0;
    Surroundings      near(*this, q, c);
    for (int64_t r = 0; r <= maxRing; r++)
    {
      if (r > 0)
      {
        // Distance from q to the outside of the block of rings below r, which
        // bounds that of every voxel left. The points of these voxels may lie
        // up to the slack inside of the block:
        double toOutside = std::numeric_limits<double>::max();
        for (int a = 0; a < 3; a++)
        {
          const double lo = static_cast<double>(c[a] - (r - 1)) * size_ + slack_;
          const double hi = static_cast<double>(c[a] + r) * size_ - slack_;
          toOutside       = std::min({toOutside, q[a] - lo, hi - q[a]});
        }
        toOutside = std::max(toOutside, 0.0);
        if (!reachable(toOutside * toOutside, bound2))
        {
          return true;
        }
      }
      const bool isNear = r <= Surroundings::REACH;
      if (isNear)
      {
        near.prepareRing(r);
      }
      for (int64_t dx = -r; dx <= r; dx++)
      {
        const bool   xEdge = dx == -r || dx == r;
        const double dX2   = isNear ? near.axisDistSqr(0, dx) : axisDistSqr(q[0], c[0] + dx);
        for (int64_t dy = -r; dy <= r; dy++)
        {
          // Only the shell: every z on its x and y faces, else its two z faces.
          const bool        xyEdge = xEdge || dy == -r || dy == r;
          const int64_t     dzStep = (xyEdge || r == 0) ? 1 : 2 * r;
          const std::size_t cells  = static_cast<std::size_t>(2 * r / dzStep) + 1;

          // The box bounds need no hash lookup, so check them first. If those
          // of x and y are enough, the cells of this column count anyway:
          const double dXY2 =
              dX2 + (isNear ? near.axisDistSqr(1, dy) : axisDistSqr(q[1], c[1] + dy));
          examined += cells;
          if (examined > budget)
          {
            return false;
          }
          if (!reachable(dXY2, bound2))
          {
            continue;
          }
          for (int64_t dz = -r; dz <= r; dz += dzStep)
          {
            const double d2 =
                dXY2 + (isNear ? near.axisDistSqr(2, dz) : axisDistSqr(q[2], c[2] + dz));
            if (!reachable(d2, bound2))
            {
              continue;
            }
            const int64_t v[3] = {c[0] + dx, c[1] + dy, c[2] + dz};
            if (const Voxel* vox = isNear ? near.find(dx, dy, dz) : findVoxel(v); vox != nullptr)
            {
              visit(*vox);
            }
          }
        }
      }
    }
    return true;
  }

  std::size_t knn(
      const float q[3], std::size_t k, float maxDistSqr, uint32_t* outIndices,
      float* outDistsSqr) const
  {
    if (k == 0 || live_ == 0 || !isFinite(q))
    {
      return 0;
    }

    if (k > KnnState::MAX_K)
    {
      return knnOfMany(q, k, maxDistSqr, outIndices, outDistsSqr);
    }

    KnnState state;
    state.k = k;
    state.reset(maxDistSqr);

    const auto visit = [&](const Voxel& v)
    { scanGroups_(v.pts.groups().data(), v.pts.groups().size(), q, state); };
    const auto restart = [&]() { state.reset(maxDistSqr); };

    search(q, std::sqrt(static_cast<double>(maxDistSqr)), state.bound, visit, restart);

    std::copy_n(state.slots + KnnState::PADDING, state.found, outIndices);
    std::copy_n(state.dists + KnnState::PADDING, state.found, outDistsSqr);
    return state.found;
  }

  /// knn() for a number of neighbors above the limit of KnnState.
  std::size_t knnOfMany(
      const float q[3], std::size_t k, float maxDistSqr, uint32_t* outIndices,
      float* outDistsSqr) const
  {
    std::size_t found = 0;
    float       bound = maxDistSqr;  // the k-th distance once k are found

    const auto visit = [&](const Voxel& v)
    {
      for (std::size_t i = 0; i < v.pts.size(); i++)
      {
        const Entry e  = v.pts.get(i);
        const float d2 = sqrDist(e, q);
        if (!(d2 < bound))
        {
          continue;
        }
        // Sorted insertion, after any equal distance. When full, the last one
        // drops out.
        std::size_t j = found < k ? found++ : k - 1;
        while (j > 0 && outDistsSqr[j - 1] > d2)
        {
          outDistsSqr[j] = outDistsSqr[j - 1];
          outIndices[j]  = outIndices[j - 1];
          j--;
        }
        outDistsSqr[j] = d2;
        outIndices[j]  = e.slot;
        if (found == k)
        {
          bound = outDistsSqr[k - 1];
        }
      }
    };
    const auto restart = [&]()
    {
      found = 0;
      bound = maxDistSqr;
    };
    search(q, std::sqrt(static_cast<double>(maxDistSqr)), bound, visit, restart);
    return found;
  }
};
}  // namespace

namespace mola::internal
{
std::unique_ptr<IncrementalKDTree> CreateVoxelHashIndex(float voxelSize)
{
  return std::make_unique<VoxelHashIndex>(voxelSize);
}
}  // namespace mola::internal
