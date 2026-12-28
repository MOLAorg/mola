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
 * @file   IncrementalKDTree.h
 * @brief  Incremental spatial index of mola::IncrementalPointCloud: nanoflann's
 *         incremental (self-balancing) k-d tree, or a hashed voxel grid
 * @author Jose Luis Blanco Claraco
 * @date   Jul 25, 2026
 */
#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <memory>
#include <vector>

namespace mola::internal
{
/** Abstract facade over the incremental spatial index used by
 *  mola::IncrementalPointCloud. Despite the name, Create() returns either of
 *  two implementations, see Params::type: the nanoflann incremental k-d tree
 *  (`KDTreeSingleIndexIncrementalAdaptor` and its multi-threaded variant,
 *  IncrementalKDTree.cpp) or a hashed voxel grid (VoxelHashIndex.cpp).
 *
 *  This header intentionally exposes no nanoflann type: the whole library is
 *  included by a single implementation file that pulls in no MRPT header.
 *  MRPT bundles (and its binaries are compiled against) its own copy of
 *  nanoflann, which is typically older than the one providing the incremental
 *  index. Both copies declare the same non-template entities, so letting them
 *  be visible to the same translation unit -- or exporting either of them
 *  through a public header -- would be an ODR violation with real
 *  memory-corruption potential. See IncrementalKDTree.cpp.
 *
 *  Point coordinates are *not* owned here: the index only stores point indices
 *  ("slots") into externally-owned x/y/z buffers, see setPointBuffers().
 */
class IncrementalKDTree
{
 public:
  /// Mirrors mola::PointIndexType, whose header cannot be included here.
  enum class Type : uint8_t
  {
    KDTree = 0,
    VoxelHash
  };

  struct Params
  {
    Type type = Type::KDTree;

    /// k-d tree only: run the balancing rebuilds on a background thread.
    bool async_rebuild = false;

    /// k-d tree only: weight-balance and tombstone-fraction rebuild thresholds.
    float alpha_balance = 0.75f;
    float alpha_deleted = 0.5f;

    /// Voxel hash only: voxel side length.
    float voxel_size = 1.0f;
  };

  struct Neighbor
  {
    uint32_t index    = 0;
    float    dist_sqr = 0;
  };

  [[nodiscard]] static std::unique_ptr<IncrementalKDTree> Create(const Params& p);

  virtual ~IncrementalKDTree();

  IncrementalKDTree(const IncrementalKDTree&)            = delete;
  IncrementalKDTree& operator=(const IncrementalKDTree&) = delete;

  /** @name Dataset binding
   *  @{ */

  /** Rebinds the coordinate buffers the index reads point coordinates from.
   *  Must be called again after anything that may have reallocated them
   *  (i.e. after growing the owner point cloud).
   */
  virtual void setPointBuffers(
      const float* xs, const float* ys, const float* zs, std::size_t count) = 0;

  /** @} */

  /** @name Modifiers
   *  @{ */

  /// Pre-sizes internal structures for an expected point count.
  virtual void reserve(std::size_t n) = 0;

  /// Drops the whole tree (and any pending background rebuild).
  virtual void clear() = 0;

  virtual void addPoint(uint32_t index)                           = 0;
  virtual void addPoints(uint32_t firstIndex, uint32_t lastIndex) = 0;
  virtual void removePoint(uint32_t index)                        = 0;

  /** Removes every point outside the given axis-aligned box: the sliding
   *  window map-trimming primitive.
   */
  virtual void keepOnlyPointsInsideBox(const float minCorner[3], const float maxCorner[3]) = 0;

  /** Point slots that became physically free since the last call, so the
   *  owner can recycle them. In the k-d tree removal is lazy (tombstones), so
   *  slots only show up here once an actual rebuild reclaimed them; in the
   *  voxel hash, right after their removal.
   */
  [[nodiscard]] virtual std::vector<uint32_t> acquireRemovedPoints() = 0;

  /// Blocks until any in-flight background rebuild has been integrated.
  virtual void waitForPendingRebuilds() = 0;

  /** @} */

  /** @name Persistence (index topology only; point coordinates are NOT
   *  stored, see setPointBuffers())
   *  @{ */

  /** Serializes the tree topology to a binary stream, so it does not have to
   *  be rebuilt (an O(N log N) bulk build) the next time this same point set
   *  is indexed. k-d tree only: the voxel hash, built in O(N), throws
   *  std::logic_error from both methods. Requires nanoflann >= 1.11.0 (the release that added
   *  saveIndex()/loadIndex() to the incremental index); throws
   *  std::runtime_error on older builds. Blocks on any in-flight background
   *  rebuild first (see waitForPendingRebuilds()).
   */
  virtual void saveIndex(std::ostream& stream) = 0;

  /** Loads a topology previously written by saveIndex(). Must be called right
   *  after construction (or clear()), on an index already bound (via
   *  setPointBuffers()) to the same point coordinates that were indexed when
   *  saveIndex() was called. Requires nanoflann >= 1.11.0; throws
   *  std::runtime_error on older builds.
   */
  virtual void loadIndex(std::istream& stream) = 0;

  /** @} */

  /** @name Observers
   *  @{ */

  /// Number of live (non-removed) points.
  [[nodiscard]] virtual std::size_t size() const = 0;

  /// Number of nodes physically stored (live + not-yet-reclaimed tombstones).
  [[nodiscard]] virtual std::size_t physicalSize() const = 0;

  /** Changes whenever the indexed point set may have changed (insertions,
   *  removals, clear, load), and is unique across index instances, so a cache
   *  keyed on it never outlives the content it was computed from.
   */
  [[nodiscard]] uint64_t contentVersion() const { return content_version_; }

  /// Appends the live point slots into `out`.
  virtual void snapshotLiveIndices(std::vector<uint32_t>& out) const = 0;

  /** O(1) AABB of the points in the index (a conservative superset of the live
   *  set, since not-yet-reclaimed tombstones still contribute).
   *  \return false if the index is empty, in which case the outputs are unset.
   */
  [[nodiscard]] virtual bool boundingBox(float minCorner[3], float maxCorner[3]) const = 0;

  /** @} */

  /** @name Queries
   *  @{ */

  /// \return the number of neighbors actually found (<= k).
  [[nodiscard]] virtual std::size_t knnSearch(
      const float query[3], std::size_t k, uint32_t* outIndices, float* outDistsSqr) const = 0;

  /// As knnSearch(), but discarding neighbors farther than `maxDistSqr`.
  [[nodiscard]] virtual std::size_t knnSearchWithinRadius(
      const float query[3], std::size_t k, float maxDistSqr, uint32_t* outIndices,
      float* outDistsSqr) const = 0;

  /// Appends every neighbor closer than `radiusSqr` (squared distance), closest first.
  virtual void radiusSearch(
      const float query[3], float radiusSqr, std::vector<Neighbor>& out) const = 0;

  /** Whether there is a point closer than `radiusSqr` (squared distance) whose
   *  value in `slotValues`, one per point slot, is not above `maxValue`.
   */
  [[nodiscard]] virtual bool hasPointWithin(
      const float query[3], float radiusSqr, const float* slotValues, float maxValue) const
  {
    std::vector<Neighbor> near;
    radiusSearch(query, radiusSqr, near);
    return std::any_of(
        near.begin(), near.end(),
        [&](const Neighbor& n) { return slotValues[n.index] <= maxValue; });
  }

  /** @} */

 protected:
  IncrementalKDTree() { markContentChanged(); }

  void markContentChanged() { content_version_ = nextContentVersion(); }

 private:
  static uint64_t nextContentVersion()
  {
    static std::atomic<uint64_t> next{0};
    return ++next;
  }

  uint64_t content_version_ = 0;
};

}  // namespace mola::internal
