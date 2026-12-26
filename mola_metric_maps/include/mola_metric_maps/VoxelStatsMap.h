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
 * @file   VoxelStatsMap.h
 * @brief  Voxel map of running surface statistics (mean and scatter per cell)
 * @author Jose Luis Blanco Claraco
 * @date   Dec 02, 2026
 */
#pragma once

#include <mola_metric_maps/OptionsCapable.h>
#include <mola_metric_maps/StableHashMap.h>
#include <mola_metric_maps/index3d_t.h>
#include <mp2p_icp/MetricMapMergeCapable.h>
#include <mp2p_icp/NearestCellCapable.h>
#include <mrpt/img/TColor.h>
#include <mrpt/maps/CMetricMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/math/TBoundingBox.h>
#include <mrpt/math/TPoint3D.h>
#include <tsl/robin_map.h>

#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace mola
{
/** A voxel map of running surface statistics: each cell keeps the mean and
 * the scatter of the points inserted into it, and offers a plane or Gaussian
 * model of the surface inside it.
 *
 * - Statistics, not points. One update per touched cell and scan, so
 *   insertion is O(points) and cheap enough to run every scan.
 * - Equal weight per scan (default): the n points a scan puts in a cell weigh
 *   1/n each, so a scan counts once wherever its density.
 * - Maturity: a cell is offered to a matcher only after `min_scans_active`
 *   scans and `min_points_active` points. While the map itself has received
 *   fewer scans than that, the bound is the number received, so a new map is
 *   usable from its second scan.
 * - Model: a plane if its smallest eigenvalue is below the squared
 *   `plane_max_thickness` and its second one exceeds `plane_min_ratio` times
 *   the first; a Gaussian otherwise. Models are refreshed at insertion, so
 *   queries are pure reads.
 * - Metric: covariances are in m^2.
 * - Frame change and merging (mp2p_icp::MetricMapMergeCapable): a cell is
 *   moved by its statistics (mean' = R mean + t, scatter' = R scatter R^T)
 *   and re-binned by its moved mean; cells that land in the same voxel are
 *   merged into the statistics of the union of their points. A cell keeps no
 *   points, so its extent is not split across the new grid.
 *
 * Low-support cells: a cell fed by a single scan line (ring) holds a line, and
 *   a line does not define a surface normal: the plane test would take the
 *   direction of least sensor noise instead. With `low_support_policy: drop`,
 *   cells fed by fewer than `low_support_min_rings` rings are not offered to
 *   matchers. The rings come from the `ring` field of the inserted clouds. A
 *   cell that also holds points without one is never withheld, so clouds
 *   without a ring field are never affected. Off by default. A matcher can
 *   instead weigh such cells by itself: the number of rings of each cell is
 *   offered in mp2p_icp::NearestCellCapable::CellRef::rings.
 *
 * Diagnostics: if the environment variable `MOLA_VOXELSTATSMAP_FILE` names a
 * writable file, one line per inserted scan is appended with the cell counts
 * (touched, new and total; active, planes and Gaussians overall; active and
 * planes within 30 m of the robot; cells dropped by the low-support policy).
 * Off by default.
 *
 * It implements mp2p_icp::NearestCellCapable for mp2p_icp::Matcher_VoxelCell,
 * and mp2p_icp::MetricMapMergeCapable, so a mp2p_icp::metric_map_t holding it
 * can be merged or moved to another frame.
 *
 * The cell model follows the covariance-informed cells of CIO-LIO (running
 * weighted mean and scatter, plane or Gaussian by the eigenvalues), with a
 * bounded neighbor search added for platforms without an inertial prediction.
 */
class VoxelStatsMap : public mrpt::maps::CMetricMap,
                      public mp2p_icp::NearestCellCapable,
                      public mp2p_icp::MetricMapMergeCapable,
                      public mola::OptionsCapable
{
  DEFINE_SERIALIZABLE(VoxelStatsMap, mola)
 public:
  VoxelStatsMap(const VoxelStatsMap&)            = default;
  VoxelStatsMap& operator=(const VoxelStatsMap&) = default;
  VoxelStatsMap(VoxelStatsMap&&)                 = default;
  VoxelStatsMap& operator=(VoxelStatsMap&&)      = default;

  using global_index3d_t = index3d_t<int32_t>;

  /** @name Construction and main parameters
   *  @{ */

  /** @param voxel_size Cell size [meters] */
  VoxelStatsMap(float voxel_size = 0.5f);

  ~VoxelStatsMap() override;

  /** Resets the cell size, and *clears* the map. */
  void setVoxelProperties(float voxel_size);

  [[nodiscard]] float voxelSize() const { return voxel_size_; }

  /** @} */

  /** @name Indices and coordinates
   *  @{ */

  /// Largest cell index magnitude accepted (neighbor offsets and index
  /// differences then stay far from int32 overflow).
  static constexpr int32_t MAX_ABS_INDEX = int32_t(1) << 29;

  /// Whether a point can be given a cell index: finite, and within
  /// MAX_ABS_INDEX cells of the origin, so index arithmetic cannot overflow.
  [[nodiscard]] bool isIndexable(double x, double y, double z) const
  {
    const double lim = static_cast<double>(MAX_ABS_INDEX) * voxel_size_;
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z) && std::abs(x) < lim &&
           std::abs(y) < lim && std::abs(z) < lim;
  }

  /// Index of the cell containing a point (see isIndexable()).
  [[nodiscard]] global_index3d_t coordToGlobalIdx(double x, double y, double z) const
  {
    return {
        static_cast<int32_t>(std::floor(x / voxel_size_)),
        static_cast<int32_t>(std::floor(y / voxel_size_)),
        static_cast<int32_t>(std::floor(z / voxel_size_))};
  }

  /// Coordinates of the center of a cell.
  [[nodiscard]] mrpt::math::TPoint3D globalIdxToCenter(const global_index3d_t& idx) const
  {
    return {
        (static_cast<double>(idx.cx) + 0.5) * voxel_size_,
        (static_cast<double>(idx.cy) + 0.5) * voxel_size_,
        (static_cast<double>(idx.cz) + 0.5) * voxel_size_};
  }

  /** @} */

  /** @name Data structures
   *  @{ */

  struct Cell
  {
    Cell() = default;

    /// Weighted mean of the points, relative to the cell center [m].
    float mean[3] = {0, 0, 0};

    /// Weighted scatter about the mean: xx, xy, xz, yy, yz, zz [m^2].
    float scatter[6] = {0, 0, 0, 0, 0, 0};

    /// Sum of the point weights, and of their squares.
    float w_sum  = 0;
    float w2_sum = 0;

    /// The inserted point closest to the cell center, relative to it [m].
    float rep[3] = {0, 0, 0};

    /// Squared distance of `rep` to the cell center [m^2].
    float rep_d2 = std::numeric_limits<float>::max();

    /// Points inserted.
    uint32_t points = 0;

    /// Scans that put at least one point here.
    uint16_t scans = 0;

    /// Statistics changed since the model was last computed.
    bool dirty = false;

    /// Withheld by the low-support policy alone at the last model refresh.
    bool low_support_withheld = false;

    /// Fed by points without a ring id, so `rings` does not describe its support.
    bool unringed = false;

    /// The scan lines (ring ids, modulo 128) that fed the cell, as bits.
    uint64_t rings[2] = {0, 0};

    /// The model offered to matchers, in the map frame.
    mp2p_icp::NearestCellCapable::CellRef ref;

    /// Number of distinct scan lines that fed the cell, as told by the ring ids
    /// modulo 128: two scan lines 128 ids apart are too far from each other to
    /// share a small cell. Zero if unknown: any point without a ring id may come
    /// from a scan line of its own.
    [[nodiscard]] uint32_t ringCount() const
    {
      if (unringed)
      {
        return 0;
      }
      return static_cast<uint32_t>(__builtin_popcountll(rings[0]) + __builtin_popcountll(rings[1]));
    }
  };

  using cells_map_t = StableHashMap<global_index3d_t, Cell, index3d_hash<int32_t>>;

  /** The statistics of one cell, in the map frame. */
  struct CellStats
  {
    mrpt::math::TPoint3D        mean;
    mrpt::math::CMatrixDouble33 cov;  //!< unbiased [m^2]; zero if undefined
    mrpt::math::TPoint3D        representative;
    uint32_t                    points = 0;
    uint16_t                    scans  = 0;
    mp2p_icp::CellModel         model  = mp2p_icp::CellModel::Inactive;
  };

  /** @} */

  /** @name Data access and insertion API
   *  @{ */

  /** Inserts a point cloud as one scan: `pts` are given in a frame whose
   *  pose in the map is `cloudPose`. `robotPosition` is used to prune far
   *  cells. */
  void insertScan(
      const mrpt::maps::CPointsMap& pts, const mrpt::poses::CPose3D& cloudPose,
      const mrpt::math::TPoint3D& robotPosition);

  /// Number of cells, active or not.
  [[nodiscard]] size_t size() const { return cells_.size(); }

  /// Scans inserted since the map was last cleared.
  [[nodiscard]] uint32_t scansInserted() const { return scans_inserted_; }

  /// The number of scans a cell needs to be offered to a matcher now.
  [[nodiscard]] uint32_t effectiveMinScans() const;

  /// Whether a cell is offered to matchers.
  [[nodiscard]] bool isActive(const Cell& c) const
  {
    return c.ref.model != mp2p_icp::CellModel::Inactive && c.scans >= effectiveMinScans() &&
           c.points >= insertionOptions.min_points_active;
  }

  [[nodiscard]] const cells_map_t& cells() const { return cells_; }

  /// The statistics of a cell, if it exists.
  [[nodiscard]] std::optional<CellStats> cellStats(const global_index3d_t& idx) const;

  void visitAllCells(const std::function<void(const global_index3d_t&, const Cell&)>& f) const;

  mrpt::math::TBoundingBoxf boundingBox() const override;

  /** @} */

  /** @name API of the NearestCellCapable interface
   *  @{ */

  [[nodiscard]] CellQuery nn_search_cell(
      const mrpt::math::TPoint3Df& p_global, bool neighbor_fallback) const override;

  /** @} */

  /** @name API of the MetricMapMergeCapable interface
   *  @{ */

  /** Adds the cells of another VoxelStatsMap with the same voxel size, moved
   *  first by `otherRelativePose` if given (as transform_map_left_multiply()
   *  does). Both maps saw different scans, so the scan counts of merged cells,
   *  and of the maps, add up. Throws, leaving this map unchanged, if a moved
   *  cell would be out of the indexable range (see isIndexable()). The cost
   *  is proportional to the source map. */
  void merge_with(
      const mp2p_icp::MetricMapMergeCapable&     source,
      const std::optional<mrpt::poses::CPose3D>& otherRelativePose = std::nullopt) override;

  /** Re-expresses the map in another frame, p' = b (+) p: each cell is moved
   *  and re-binned by its new mean, and cells landing in the same voxel are
   *  merged. Those mostly saw the same scans, so a merged cell keeps the
   *  larger of their scan counts, not the sum. Models are recomputed. Throws,
   *  leaving the map unchanged, if a moved cell would be out of the indexable
   *  range (see isIndexable()). */
  void transform_map_left_multiply(const mrpt::poses::CPose3D& b) override;

  /** @} */

  /** @name Public virtual methods implementation for CMetricMap
   *  @{ */

  std::string asString() const override;

  void getVisualizationInto(mrpt::viz::CSetOfObjects& outObj) const override;

  bool isEmpty() const override;

  void saveMetricMapRepresentationToFile(const std::string& filNamePrefix) const override;

  /// Means of the active cells, for visualization and for the ROS bridge.
  const mrpt::maps::CSimplePointsMap* getAsSimplePointsMap() const;

  [[nodiscard]] const mrpt::maps::CPointsMap* asPointsMapView() const override
  {
    return getAsSimplePointsMap();
  }

  /** @} */

  /** Options that configure the map structure. Changing `voxel_size` once
   *  the map holds data discards its contents. */
  struct TCreationOptions : public mrpt::config::CLoadableOptions
  {
    TCreationOptions() = default;

    void loadFromConfigFile(
        const mrpt::config::CConfigFileBase& source, const std::string& section) override;
    void dumpToTextStream(std::ostream& out) const override;

    float voxel_size = 0.5f;
  };
  TCreationOptions creationOptions;

  /** What to do with a cell fed by too few scan lines (see the class docs). */
  enum class LowSupportPolicy : uint8_t
  {
    None = 0,
    Drop = 1,
  };

  /** Options for insertion and for the cell models. */
  struct TInsertionOptions : public mrpt::config::CLoadableOptions
  {
    TInsertionOptions() = default;

    void loadFromConfigFile(
        const mrpt::config::CConfigFileBase& source, const std::string& section) override;
    void dumpToTextStream(std::ostream& out) const override;

    void writeToStream(mrpt::serialization::CArchive& out) const;
    void readFromStream(mrpt::serialization::CArchive& in);

    /** If true, the n points a scan puts in a cell weigh 1/n each; if false,
     *  every point weighs 1. */
    bool equal_weight_per_scan = true;

    /** Scans a cell must have seen to be offered to matchers. */
    uint32_t min_scans_active = 5;

    /** Points a cell must hold to have a model. */
    uint32_t min_points_active = 5;

    /** Largest plane thickness (sqrt of the smallest eigenvalue) [m]. */
    double plane_max_thickness = 0.03;

    /** A plane also needs its second eigenvalue to exceed this times the
     *  first, so its normal is well defined. 0 disables the test. */
    double plane_min_ratio = 20.0;

    /** If >0, the weight of a cell's past is capped at this many scans, so
     *  older scans fade. 0: no cap. Requires `equal_weight_per_scan` (a
     *  scan's weight is then one), checked at insertion. */
    double max_scans_per_cell = 0;

    /** If >0, cells farther than this (Chebyshev distance) [m] from the
     *  robot are removed. Both limits are applied at the start of each
     *  insertion, so the cells the latest scan added stay until the next. */
    double remove_cells_farther_than = 0;

    /** If >0, a soft limit on the number of cells: the farthest go first,
     *  and cells tied at the cutoff distance are all kept, so a few more than
     *  max_cells may remain. */
    uint64_t max_cells = 0;

    /** Policy for cells fed by fewer than `low_support_min_rings` rings, and
     *  at least one (clouds without a ring field are not affected): `none`
     *  (default) or `drop` (not offered to matchers). */
    LowSupportPolicy low_support_policy = LowSupportPolicy::None;

    uint32_t low_support_min_rings = 2;

    /* The classification options (`min_points_active`, `plane_max_thickness`,
     * `plane_min_ratio`) and the low-support options (`low_support_policy`,
     * `low_support_min_rings`) are applied when a cell's model is refreshed, i.e.
     * when a scan touches it; `min_points_active` is also checked by
     * isActive(). */
  };
  TInsertionOptions insertionOptions;

  /** Rendering options, used in getVisualizationInto(). */
  struct TRenderOptions : public mrpt::config::CLoadableOptions
  {
    void loadFromConfigFile(
        const mrpt::config::CConfigFileBase& source, const std::string& section) override;
    void dumpToTextStream(std::ostream& out) const override;

    void writeToStream(mrpt::serialization::CArchive& out) const;
    void readFromStream(mrpt::serialization::CArchive& in);

    float point_size = 3.0f;

    mrpt::img::TColorf plane_color{.0f, .8f, .0f};
    mrpt::img::TColorf gaussian_color{.2f, .4f, 1.0f};
  };
  TRenderOptions renderOptions;

  // mola::OptionsCapable interface:
  [[nodiscard]] std::map<std::string, mrpt::config::CLoadableOptions*> optionsByName() override;
  bool                                                                 trySetCreationOptions(
                                                                      const mrpt::config::CConfigFileBase& cfg, const std::string& section) override;

 public:
  // Interface for use within a mrpt::maps::CMultiMetricMap:
  MAP_DEFINITION_START(VoxelStatsMap)
  float voxel_size = 0.5f;

  mola::VoxelStatsMap::TInsertionOptions insertionOpts;
  mola::VoxelStatsMap::TRenderOptions    renderOpts;
  MAP_DEFINITION_END(VoxelStatsMap)

 private:
  float voxel_size_ = 0.5f;

  cells_map_t cells_;

  /// The indices of `cells_`, by cubic blocks of cells, so pruning the far ones
  /// only visits the blocks at the border. Kept up to date by the insertion of
  /// scans; empty, to be built again when needed, after any other change.
  using blocks_map_t =
      tsl::robin_map<global_index3d_t, std::vector<global_index3d_t>, index3d_hash<int32_t>>;
  blocks_map_t blocks_;

  uint32_t scans_inserted_ = 0;

  /// Working memory of insertPointsAsScan(), kept from one scan to the next.
  class ScanGroups;

  /// Working memory is not part of the contents of a map, so it is not copied nor
  /// moved with them: each map creates its own when it needs it.
  struct ScanGroupsPtr
  {
    ScanGroupsPtr() = default;
    ScanGroupsPtr(const ScanGroupsPtr&) {}
    ScanGroupsPtr& operator=(const ScanGroupsPtr&) { return *this; }
    ~ScanGroupsPtr() = default;

    std::shared_ptr<ScanGroups> ptr;
  };
  ScanGroupsPtr scanGroups_;

  mutable mrpt::maps::CSimplePointsMap::Ptr cachedPoints_;
  /// The activity thresholds cachedPoints_ was built with.
  mutable std::pair<uint32_t, uint32_t>            cachedPointsThresholds_{0, 0};
  mutable std::optional<mrpt::math::TBoundingBoxf> cachedBoundingBox_;

  void invalidateCaches();

  /// Recomputes the model of a cell from its statistics.
  void updateModel(const global_index3d_t& idx, Cell& c) const;

  /// Builds `blocks_` from `cells_`.
  void rebuildBlocks();

  /// Removes cells far from the robot, see TInsertionOptions.
  void pruneFarCells(const mrpt::math::TPoint3D& robotPosition);

  /// The cells of `src` (same voxel size) moved by `pose` and re-binned by
  /// their moved means; cells of `src` landing in the same voxel are merged as
  /// having seen the same scans. The identity keeps every cell in its voxel.
  /// Throws if a moved mean cannot be indexed, so callers change nothing then.
  [[nodiscard]] cells_map_t movedCells(
      const cells_map_t& src, const mrpt::poses::CPose3D& pose) const;

  /// Recomputes the models of the cells of `cells` marked dirty.
  void updateDirtyModels(cells_map_t& cells) const;

  /// The core of insertScan(), from raw coordinates. `rings`, if not null,
  /// holds the scan line of each point.
  void insertPointsAsScan(
      const mrpt::poses::CPose3D& cloudPose, const float* xs, const float* ys, const float* zs,
      size_t n, const mrpt::math::TPoint3D& robotPosition, const uint16_t* rings = nullptr);

  /// Whether the low-support policy keeps the cell from being offered.
  [[nodiscard]] bool isLowSupportDropped(const Cell& c) const;

 protected:
  void internal_clear() override;

 private:
  bool internal_insertObservation(
      const mrpt::obs::CObservation&                   obs,
      const std::optional<const mrpt::poses::CPose3D>& robotPose = std::nullopt) override;

  double internal_computeObservationLikelihood(
      const mrpt::obs::CObservation& obs, const mrpt::poses::CPose3D& takenFrom) const override;

  bool internal_canComputeObservationLikelihood(const mrpt::obs::CObservation& obs) const override;
};

}  // namespace mola
