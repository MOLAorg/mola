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
 * @file   VoxelStatsMap.cpp
 * @brief  Voxel map of running surface statistics (mean and scatter per cell)
 * @author Jose Luis Blanco Claraco
 * @date   Dec 02, 2026
 */

#include <mola_metric_maps/VoxelStatsMap.h>
#include <mrpt/config/CConfigFileBase.h>  // MRPT_LOAD_CONFIG_VAR
#include <mrpt/core/bits_math.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/viz/CPointCloudColoured.h>
#include <mrpt/viz/CSetOfObjects.h>

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <atomic>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <vector>

#if defined(MOLA_METRIC_MAPS_USE_TBB)
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#endif

using namespace mola;

namespace
{
/// Thickness margin [m^2] of the plane test, as in CIO-LIO's cells.
constexpr double PLANE_THICKNESS_EPSILON = 1e-4;

/// Grain size of the parallel per-cell updates.
constexpr size_t CELL_GRAIN_SIZE = 256;

/// A scan that touches more cells than this does not leave its working memory for
/// the next ones. So, what is kept takes about 10 MB at most.
constexpr size_t MAX_KEPT_GROUPS = 65536;

/// The points one scan puts in one cell, relative to the cell center.
struct ScanGroup
{
  VoxelStatsMap::global_index3d_t idx;
  VoxelStatsMap::Cell*            cell = nullptr;

  uint32_t n        = 0;
  double   sum[3]   = {0, 0, 0};
  double   sumsq[6] = {0, 0, 0, 0, 0, 0};  // xx, xy, xz, yy, yz, zz
  float    rep[3]   = {0, 0, 0};
  float    rep_d2   = std::numeric_limits<float>::max();

  uint64_t rings[2] = {0, 0};  // scan lines seen, as bits
  bool     unringed = false;  // points without a ring id

  void addRing(uint16_t ring)
  {
    const unsigned r = ring & 127U;
    rings[r >> 6] |= uint64_t(1) << (r & 63U);
  }

  void add(double dx, double dy, double dz)
  {
    n++;
    sum[0] += dx;
    sum[1] += dy;
    sum[2] += dz;
    sumsq[0] += dx * dx;
    sumsq[1] += dx * dy;
    sumsq[2] += dx * dz;
    sumsq[3] += dy * dy;
    sumsq[4] += dy * dz;
    sumsq[5] += dz * dz;
    const auto d2 = static_cast<float>(dx * dx + dy * dy + dz * dz);
    if (d2 < rep_d2)
    {
      rep_d2 = d2;
      rep[0] = static_cast<float>(dx);
      rep[1] = static_cast<float>(dy);
      rep[2] = static_cast<float>(dz);
    }
  }
};

/// a + b, saturated at the largest uint32_t.
uint32_t saturatingAdd(uint32_t a, uint32_t b)
{
  return static_cast<uint32_t>(std::min<uint64_t>(
      std::numeric_limits<uint32_t>::max(), static_cast<uint64_t>(a) + static_cast<uint64_t>(b)));
}

Eigen::Matrix3d symFromUpper(const float* c)
{
  Eigen::Matrix3d m;
  m << c[0], c[1], c[2], c[1], c[3], c[4], c[2], c[4], c[5];
  return m;
}

/// Unbiased covariance of a cell, or nullopt if undefined (a single point).
std::optional<Eigen::Matrix3d> cellCovariance(const VoxelStatsMap::Cell& c)
{
  const double W = c.w_sum;
  if (!(W > 0))
  {
    return {};
  }
  const double denom = W - static_cast<double>(c.w2_sum) / W;
  if (!(denom > 0))
  {
    return {};
  }
  return symFromUpper(c.scatter) / denom;
}

/// Merges one scan group into a cell (weighted Chan update).
void mergeGroup(
    VoxelStatsMap::Cell& c, const ScanGroup& g, bool equalWeightPerScan, double maxScansPerCell)
{
  const double n  = g.n;
  const double w  = equalWeightPerScan ? 1.0 / n : 1.0;
  const double gw = w * n;

  const Eigen::Vector3d gmean = Eigen::Vector3d(g.sum[0], g.sum[1], g.sum[2]) / n;
  Eigen::Matrix3d       gscat;
  gscat << g.sumsq[0], g.sumsq[1], g.sumsq[2], g.sumsq[1], g.sumsq[3], g.sumsq[4], g.sumsq[2],
      g.sumsq[4], g.sumsq[5];
  gscat -= n * gmean * gmean.transpose();

  const double          W       = c.w_sum;
  const double          Wnew    = W + gw;
  const Eigen::Vector3d mean    = Eigen::Vector3d(c.mean[0], c.mean[1], c.mean[2]);
  const Eigen::Vector3d delta   = gmean - mean;
  const Eigen::Vector3d meanNew = mean + (gw / Wnew) * delta;

  Eigen::Matrix3d S = symFromUpper(c.scatter);
  S += w * gscat + (W * gw / Wnew) * delta * delta.transpose();

  double W2 = static_cast<double>(c.w2_sum) + n * w * w;
  double Wf = Wnew;

  // Optional forgetting: scaling every past weight by f keeps the covariance
  // and lowers the share of the past in future updates.
  if (maxScansPerCell > 0 && Wf > maxScansPerCell)
  {
    const double f = maxScansPerCell / Wf;
    Wf *= f;
    W2 *= f * f;
    S *= f;
  }

  for (int i = 0; i < 3; i++)
  {
    c.mean[i] = static_cast<float>(meanNew[i]);
  }
  c.scatter[0] = static_cast<float>(S(0, 0));
  c.scatter[1] = static_cast<float>(S(0, 1));
  c.scatter[2] = static_cast<float>(S(0, 2));
  c.scatter[3] = static_cast<float>(S(1, 1));
  c.scatter[4] = static_cast<float>(S(1, 2));
  c.scatter[5] = static_cast<float>(S(2, 2));
  c.w_sum      = static_cast<float>(Wf);
  c.w2_sum     = static_cast<float>(W2);
  c.rings[0] |= g.rings[0];
  c.rings[1] |= g.rings[1];
  c.unringed = c.unringed || g.unringed;

  if (g.rep_d2 < c.rep_d2)
  {
    c.rep_d2 = g.rep_d2;
    c.rep[0] = g.rep[0];
    c.rep[1] = g.rep[1];
    c.rep[2] = g.rep[2];
  }

  c.points = saturatingAdd(c.points, g.n);
  if (c.scans < std::numeric_limits<uint16_t>::max())
  {
    c.scans++;
  }
  c.dirty = true;
}

void storeScatter(VoxelStatsMap::Cell& c, const Eigen::Matrix3d& S)
{
  c.scatter[0] = static_cast<float>(S(0, 0));
  c.scatter[1] = static_cast<float>(S(0, 1));
  c.scatter[2] = static_cast<float>(S(0, 2));
  c.scatter[3] = static_cast<float>(S(1, 1));
  c.scatter[4] = static_cast<float>(S(1, 2));
  c.scatter[5] = static_cast<float>(S(2, 2));
}

/// Merges cell `b` into cell `a`, both relative to the same cell center: the
/// statistics of the union of their weighted points (Chan's parallel update).
/// `sameScans`: both were seen by (mostly) the same scans, so the scan count
/// is the larger one instead of the sum.
void mergeCells(VoxelStatsMap::Cell& a, const VoxelStatsMap::Cell& b, bool sameScans)
{
  const double          Wa = a.w_sum;
  const double          Wb = b.w_sum;
  const double          W  = Wa + Wb;
  const Eigen::Vector3d ma(a.mean[0], a.mean[1], a.mean[2]);
  const Eigen::Vector3d mb(b.mean[0], b.mean[1], b.mean[2]);

  Eigen::Vector3d mean = ma;
  Eigen::Matrix3d S    = symFromUpper(a.scatter) + symFromUpper(b.scatter);
  if (W > 0)
  {
    const Eigen::Vector3d delta = mb - ma;
    mean                        = ma + (Wb / W) * delta;
    S += (Wa * Wb / W) * delta * delta.transpose();
  }

  for (int i = 0; i < 3; i++)
  {
    a.mean[i] = static_cast<float>(mean[i]);
  }
  storeScatter(a, S);
  a.w_sum  = static_cast<float>(W);
  a.w2_sum = a.w2_sum + b.w2_sum;
  a.rings[0] |= b.rings[0];
  a.rings[1] |= b.rings[1];
  a.unringed = a.unringed || b.unringed;

  if (b.rep_d2 < a.rep_d2)
  {
    a.rep_d2 = b.rep_d2;
    a.rep[0] = b.rep[0];
    a.rep[1] = b.rep[1];
    a.rep[2] = b.rep[2];
  }

  a.points                     = saturatingAdd(a.points, b.points);
  constexpr uint32_t MAX_SCANS = std::numeric_limits<uint16_t>::max();
  if (sameScans)
  {
    a.scans = std::max(a.scans, b.scans);
  }
  else
  {
    a.scans = static_cast<uint16_t>(
        std::min<uint32_t>(MAX_SCANS, static_cast<uint32_t>(a.scans) + b.scans));
  }
  a.dirty = true;
}

/** Optional per-insertion diagnostics: if MOLA_VOXELSTATSMAP_FILE names a
 *  writable file, one line per inserted scan with the cell counts. Off by
 *  default; it does not change the map. */
std::ostream* insertionStream()
{
  static std::unique_ptr<std::ofstream> s_file = []() -> std::unique_ptr<std::ofstream>
  {
    const char* path = ::getenv("MOLA_VOXELSTATSMAP_FILE");
    if (!path || !path[0])
    {
      return {};
    }
    auto f = std::make_unique<std::ofstream>(path, std::ios::out | std::ios::app);
    if (!f->is_open())
    {
      return {};
    }
    *f << "# call\tscans\tx\ty\tz\tpoints\ttouched\tnew\tcells\tactive\tplane\tgauss"
          "\tactive_30m\tplane_30m\tlow_dropped\n";
    return f;
  }();
  return s_file ? s_file.get() : nullptr;
}

std::atomic<uint64_t> insertionCallCounter{0};
std::mutex            insertionStreamMtx;

/// Fixed visiting order of the 26 neighbors, so ties resolve the same way.
const std::array<VoxelStatsMap::global_index3d_t, 26>& neighborOffsets()
{
  static const auto offsets = []()
  {
    std::array<VoxelStatsMap::global_index3d_t, 26> o;
    size_t                                          k = 0;
    for (int dx = -1; dx <= 1; dx++)
    {
      for (int dy = -1; dy <= 1; dy++)
      {
        for (int dz = -1; dz <= 1; dz++)
        {
          if (dx == 0 && dy == 0 && dz == 0)
          {
            continue;
          }
          o[k++] = {dx, dy, dz};
        }
      }
    }
    return o;
  }();
  return offsets;
}
}  // namespace

//  =========== Begin of Map definition ============
MAP_DEFINITION_REGISTER("mola::VoxelStatsMap,VoxelStatsMap", mola::VoxelStatsMap)

VoxelStatsMap::TMapDefinition::TMapDefinition() = default;

void VoxelStatsMap::TMapDefinition::loadFromConfigFile_map_specific(
    const mrpt::config::CConfigFileBase& s, const std::string& sectionPrefix)
{
  using namespace std::string_literals;

  const std::string sSectCreation = sectionPrefix + "_creationOpts"s;
  MRPT_LOAD_CONFIG_VAR(voxel_size, float, s, sSectCreation);

  if (s.sectionExists(sectionPrefix + "_insertOpts"s))
  {
    insertionOpts.loadFromConfigFile(s, sectionPrefix + "_insertOpts"s);
  }
  if (s.sectionExists(sectionPrefix + "_renderOpts"s))
  {
    renderOpts.loadFromConfigFile(s, sectionPrefix + "_renderOpts"s);
  }
}

void VoxelStatsMap::TMapDefinition::dumpToTextStream_map_specific(std::ostream& out) const
{
  LOADABLEOPTS_DUMP_VAR(voxel_size, float);

  insertionOpts.dumpToTextStream(out);
  renderOpts.dumpToTextStream(out);
}

mrpt::maps::CMetricMap::Ptr VoxelStatsMap::internal_CreateFromMapDefinition(
    const mrpt::maps::TMetricMapInitializer& _def)
{
  const auto* def = dynamic_cast<const VoxelStatsMap::TMapDefinition*>(&_def);
  ASSERT_(def);
  auto obj = VoxelStatsMap::Create(def->voxel_size);

  obj->insertionOptions = def->insertionOpts;
  obj->renderOptions    = def->renderOpts;

  return obj;
}
//  =========== End of Map definition Block =========

IMPLEMENTS_SERIALIZABLE(VoxelStatsMap, CMetricMap, mola)

// =====================================
// Serialization
// =====================================

uint8_t VoxelStatsMap::serializeGetVersion() const { return 1; }

void VoxelStatsMap::serializeTo(mrpt::serialization::CArchive& out) const
{
  out << voxel_size_;
  insertionOptions.writeToStream(out);
  renderOptions.writeToStream(out);
  out << scans_inserted_;

  out.WriteAs<uint64_t>(cells_.size());
  for (const auto& [idx, c] : cells_)
  {
    out << idx.cx << idx.cy << idx.cz;
    for (const float v : c.mean)
    {
      out << v;
    }
    for (const float v : c.scatter)
    {
      out << v;
    }
    out << c.w_sum << c.w2_sum;
    for (const float v : c.rep)
    {
      out << v;
    }
    out << c.rep_d2 << c.points << c.scans;
    out << c.rings[0] << c.rings[1] << c.unringed;
  }
}

void VoxelStatsMap::serializeFrom(mrpt::serialization::CArchive& in, uint8_t version)
{
  switch (version)
  {
    case 0:
    case 1:
    {
      float vxSize = 0;
      in >> vxSize;
      setVoxelProperties(vxSize);

      insertionOptions.readFromStream(in);
      renderOptions.readFromStream(in);
      in >> scans_inserted_;

      const auto nCells = in.ReadAs<uint64_t>();
      cells_.reserve(nCells);
      for (uint64_t i = 0; i < nCells; i++)
      {
        global_index3d_t idx;
        in >> idx.cx >> idx.cy >> idx.cz;
        Cell c;
        for (float& v : c.mean)
        {
          in >> v;
        }
        for (float& v : c.scatter)
        {
          in >> v;
        }
        in >> c.w_sum >> c.w2_sum;
        for (float& v : c.rep)
        {
          in >> v;
        }
        in >> c.rep_d2 >> c.points >> c.scans;
        if (version >= 1)
        {
          in >> c.rings[0] >> c.rings[1] >> c.unringed;
        }
        else
        {
          c.unringed = c.points > 0;  // their rings were not recorded
        }

        // Models are not stored, but derived:
        updateModel(idx, c);
        cells_[idx] = c;
      }
      invalidateCaches();
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  };
}

// =====================================
// Construction
// =====================================

VoxelStatsMap::VoxelStatsMap(float voxel_size) { setVoxelProperties(voxel_size); }

VoxelStatsMap::~VoxelStatsMap() = default;

void VoxelStatsMap::setVoxelProperties(float voxel_size)
{
  ASSERT_GT_(voxel_size, .0f);
  voxel_size_                = voxel_size;
  creationOptions.voxel_size = voxel_size;
  this->clear();
}

void VoxelStatsMap::internal_clear()
{
  cells_.clear();
  blocks_.clear();
  scanGroups_.ptr.reset();
  scans_inserted_ = 0;
  invalidateCaches();
}

void VoxelStatsMap::invalidateCaches()
{
  cachedPoints_.reset();
  cachedBoundingBox_.reset();
}

uint32_t VoxelStatsMap::effectiveMinScans() const
{
  // A new map is usable from its second scan: cells need at most as many
  // scans as the map has received.
  // Cell::scans saturates at 65535, so a larger threshold could never be met.
  const uint32_t bound = std::min<uint32_t>(
      {insertionOptions.min_scans_active, scans_inserted_, std::numeric_limits<uint16_t>::max()});
  return std::max<uint32_t>(1, bound);
}

// =====================================
// Cell models
// =====================================

void VoxelStatsMap::updateModel(const global_index3d_t& idx, Cell& c) const
{
  c.dirty                = false;
  c.low_support_withheld = false;

  auto& r = c.ref;

  const auto center = globalIdxToCenter(idx);
  r.mean            = mrpt::math::TPoint3Df(
                 static_cast<float>(center.x + c.mean[0]), static_cast<float>(center.y + c.mean[1]),
                 static_cast<float>(center.z + c.mean[2]));
  r.model = mp2p_icp::CellModel::Inactive;
#if defined(MP2P_ICP_HAS_CELL_RINGS)
  r.rings = static_cast<uint8_t>(c.ringCount());
#endif

  const auto cov = cellCovariance(c);
  if (!cov)
  {
    return;
  }
  const Eigen::Matrix3d& C = *cov;
  r.cov[0]                 = static_cast<float>(C(0, 0));
  r.cov[1]                 = static_cast<float>(C(0, 1));
  r.cov[2]                 = static_cast<float>(C(0, 2));
  r.cov[3]                 = static_cast<float>(C(1, 1));
  r.cov[4]                 = static_cast<float>(C(1, 2));
  r.cov[5]                 = static_cast<float>(C(2, 2));

  if (c.points < insertionOptions.min_points_active)
  {
    return;
  }

  // A cell fed by a single scan line holds a line, which defines no normal:
  if (isLowSupportDropped(c))
  {
    c.low_support_withheld = true;
    return;  // not offered to matchers
  }

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es;
  es.computeDirect(C);
  const Eigen::Vector3d& ev      = es.eigenvalues();  // ascending
  const double           lambda0 = std::max(ev[0], 0.0);

  const double tau2    = mrpt::square(insertionOptions.plane_max_thickness);
  const bool   thin    = !(lambda0 - PLANE_THICKNESS_EPSILON > tau2);
  const double ratio   = insertionOptions.plane_min_ratio;
  const bool   spread  = !(ratio > 0) || ev[1] > ratio * lambda0;
  const bool   isPlane = thin && spread;

  if (isPlane)
  {
    const Eigen::Vector3d n = es.eigenvectors().col(0);
    r.normal = {static_cast<float>(n.x()), static_cast<float>(n.y()), static_cast<float>(n.z())};
    r.thickness2 = static_cast<float>(lambda0);
    r.model      = mp2p_icp::CellModel::Plane;
  }
  else
  {
    r.thickness2 = static_cast<float>(lambda0);
    r.model      = mp2p_icp::CellModel::Gaussian;
  }
}

// =====================================
// Insertion
// =====================================

namespace
{
// Cells per side of a block of VoxelStatsMap::blocks_, as a power of two.
constexpr int BLOCK_BITS = 6;

using cell_index_t = index3d_t<int32_t>;

cell_index_t blockOf(const cell_index_t& i)
{
  return cell_index_t(i.cx >> BLOCK_BITS, i.cy >> BLOCK_BITS, i.cz >> BLOCK_BITS);
}

// Chebyshev distances from a cell to the nearest and the farthest cells of a block.
std::pair<int64_t, int64_t> blockDistances(const cell_index_t& block, const cell_index_t& cell)
{
  constexpr int64_t SIDE     = int64_t(1) << BLOCK_BITS;
  int64_t           nearest  = 0;
  int64_t           farthest = 0;

  const std::pair<int32_t, int32_t> axes[] = {
      {block.cx, cell.cx}, {block.cy, cell.cy}, {block.cz, cell.cz}};
  for (const auto& [b, c] : axes)
  {
    const int64_t toFirst = static_cast<int64_t>(b) * SIDE - c;
    const int64_t toLast  = toFirst + SIDE - 1;
    nearest               = std::max({nearest, toFirst, -toLast});
    farthest              = std::max({farthest, std::abs(toFirst), std::abs(toLast)});
  }
  return {nearest, farthest};
}
}  // namespace

void VoxelStatsMap::pruneFarCells(const mrpt::math::TPoint3D& robotPosition)
{
  const bool byExtent = insertionOptions.remove_cells_farther_than > 0;
  const bool byCount = insertionOptions.max_cells > 0 && cells_.size() > insertionOptions.max_cells;
  if (!byExtent && !byCount)
  {
    return;
  }

  if (!isIndexable(robotPosition.x, robotPosition.y, robotPosition.z))
  {
    return;
  }
  const auto center    = coordToGlobalIdx(robotPosition.x, robotPosition.y, robotPosition.z);
  const auto chebyshev = [&center](const global_index3d_t& i)
  {
    const auto d = [](int32_t a, int32_t b)
    { return std::abs(static_cast<int64_t>(a) - static_cast<int64_t>(b)); };
    return std::max({d(i.cx, center.cx), d(i.cy, center.cy), d(i.cz, center.cz)});
  };

  int64_t maxDist = std::numeric_limits<int64_t>::max();
  if (byExtent)
  {
    maxDist = static_cast<int64_t>(
        std::ceil(insertionOptions.remove_cells_farther_than / static_cast<double>(voxel_size_)));
  }
  if (byCount)
  {
    // The n-th smallest distance keeps this a function of the contents and
    // the position only, not of the insertion order.
    std::vector<int64_t> dists;
    dists.reserve(cells_.size());
    for (const auto& [idx, c] : cells_)
    {
      dists.push_back(chebyshev(idx));
    }
    // Keep the max_cells nearest (and any tied with the last of them):
    const size_t last = insertionOptions.max_cells - 1;
    std::nth_element(dists.begin(), dists.begin() + static_cast<std::ptrdiff_t>(last), dists.end());
    maxDist = std::min(maxDist, dists[last]);
  }

  if (blocks_.empty())
  {
    rebuildBlocks();
  }
  for (auto it = blocks_.begin(); it != blocks_.end();)
  {
    const auto [nearest, farthest] = blockDistances(it->first, center);
    if (farthest <= maxDist)
    {
      ++it;
      continue;
    }
    auto&  indices = it.value();
    size_t kept    = 0;
    for (const auto& idx : indices)
    {
      if (nearest <= maxDist && chebyshev(idx) <= maxDist)
      {
        indices[kept++] = idx;
      }
      else
      {
        cells_.erase(idx);
      }
    }
    indices.resize(kept);
    if (indices.empty())
    {
      it = blocks_.erase(it);
    }
    else
    {
      ++it;
    }
  }
}

void VoxelStatsMap::rebuildBlocks()
{
  blocks_map_t blocks;
  for (const auto& [idx, c] : cells_)
  {
    blocks[blockOf(idx)].push_back(idx);
  }
  blocks_.swap(blocks);
}

/// The points of one scan, grouped by cell.
class VoxelStatsMap::ScanGroups
{
 public:
  /// Drops the groups, but not their memory.
  void clear()
  {
    groups_.clear();
    std::fill(slots_.begin(), slots_.end(), 0U);
  }

  /// The groups, in order of first appearance.
  [[nodiscard]] std::vector<ScanGroup>& all() { return groups_; }

  /// The group of a cell, added if it is new.
  ScanGroup& of(const global_index3d_t& idx)
  {
    if (2 * groups_.size() >= slots_.size())
    {
      growTable();
    }
    uint32_t& slot = slotOf(idx);
    if (slot == 0)
    {
      groups_.emplace_back().idx = idx;
      slot                       = static_cast<uint32_t>(groups_.size());
    }
    return groups_[slot - 1];
  }

 private:
  std::vector<ScanGroup> groups_;

  /// Hash table with linear probing: the position in `groups_` plus one, or zero
  /// if free. The indices are only in the groups, which are read anyway, so the
  /// table is small enough to stay in the cache. Its size is a power of two.
  std::vector<uint32_t> slots_;

  uint32_t& slotOf(const global_index3d_t& idx)
  {
    const std::size_t mask = slots_.size() - 1;
    std::size_t       i    = index3d_hash<int32_t>()(idx) & mask;
    while (slots_[i] != 0 && !(groups_[slots_[i] - 1].idx == idx))
    {
      i = (i + 1) & mask;
    }
    return slots_[i];
  }

  void growTable()
  {
    constexpr std::size_t MIN_SIZE = 1024;
    slots_.assign(std::max(MIN_SIZE, 2 * slots_.size()), 0U);
    for (std::size_t k = 0; k < groups_.size(); k++)
    {
      slotOf(groups_[k].idx) = static_cast<uint32_t>(k + 1);
    }
  }
};

void VoxelStatsMap::insertPointsAsScan(
    const mrpt::poses::CPose3D& cloudPose, const float* xs, const float* ys, const float* zs,
    size_t n, const mrpt::math::TPoint3D& robotPosition, const uint16_t* rings)
{
  ASSERTMSG_(
      insertionOptions.equal_weight_per_scan || !(insertionOptions.max_scans_per_cell > 0),
      "VoxelStatsMap: max_scans_per_cell counts scans, so it needs equal_weight_per_scan=true");

  pruneFarCells(robotPosition);
  invalidateCaches();

  if (n == 0)
  {
    return;
  }

  // 1/3: group the scan points by cell, in order of first appearance.
  if (!scanGroups_.ptr)
  {
    scanGroups_.ptr = std::make_shared<ScanGroups>();
  }
  auto& scanGroups = *scanGroups_.ptr;
  scanGroups.clear();

  for (size_t i = 0; i < n; i++)
  {
    double gx = 0;
    double gy = 0;
    double gz = 0;
    cloudPose.composePoint(xs[i], ys[i], zs[i], gx, gy, gz);
    if (!isIndexable(gx, gy, gz))
    {
      continue;
    }
    const auto idx = coordToGlobalIdx(gx, gy, gz);

    auto&      g = scanGroups.of(idx);
    const auto c = globalIdxToCenter(idx);
    g.add(gx - c.x, gy - c.y, gz - c.z);
    if (rings)
    {
      g.addRing(rings[i]);
    }
    else
    {
      g.unringed = true;
    }
  }

  auto& groups = scanGroups.all();

  // 2/3: find the cells, and create the new ones. The pointers stay valid, since
  // cells do not move when others are inserted.
  const bool prunes =
      insertionOptions.remove_cells_farther_than > 0 || insertionOptions.max_cells > 0;
  const bool blocksInUse = prunes && (!blocks_.empty() || cells_.empty());
  // Taken out of the map while it is incomplete: if memory runs out in the
  // middle, the next pruning finds none and builds it again.
  blocks_map_t blocks;
  blocks.swap(blocks_);
  size_t nNew = 0;
  for (auto& g : groups)
  {
    const auto [it, isNew] = cells_.try_emplace(g.idx);
    g.cell                 = &it.value();
    if (!isNew)
    {
      continue;
    }
    nNew++;
    if (blocksInUse)
    {
      blocks[blockOf(g.idx)].push_back(g.idx);
    }
  }
  if (blocksInUse)
  {
    blocks_.swap(blocks);
  }

  // 3/3: statistics and models, one cell per task:
  const bool   equalWeight = insertionOptions.equal_weight_per_scan;
  const double maxScans    = insertionOptions.max_scans_per_cell;

  const auto lambdaUpdate = [&](size_t k)
  {
    Cell& c = *groups[k].cell;
    mergeGroup(c, groups[k], equalWeight, maxScans);
    updateModel(groups[k].idx, c);
  };

#if defined(MOLA_METRIC_MAPS_USE_TBB)
  tbb::parallel_for(
      tbb::blocked_range<size_t>(0, groups.size(), CELL_GRAIN_SIZE),
      [&](const tbb::blocked_range<size_t>& r)
      {
        for (size_t k = r.begin(); k < r.end(); k++)
        {
          lambdaUpdate(k);
        }
      });
#else
  for (size_t k = 0; k < groups.size(); k++)
  {
    lambdaUpdate(k);
  }
#endif

  scans_inserted_ = saturatingAdd(scans_inserted_, 1);

  const size_t nGroups = groups.size();
  if (groups.capacity() > MAX_KEPT_GROUPS)
  {
    scanGroups_.ptr.reset();  // and `groups` with it
  }

  if (auto* dbg = insertionStream(); dbg)
  {
    size_t       nActive  = 0;
    size_t       nPlane   = 0;
    size_t       nNear    = 0;
    size_t       nNearPl  = 0;
    size_t       nLowDrop = 0;
    const double maxDist2 = 30.0 * 30.0;
    for (const auto& [idx, c] : cells_)
    {
      // Cells that would be offered but for the policy, as decided at their last refresh:
      const bool offerable =
          c.points >= insertionOptions.min_points_active && c.scans >= effectiveMinScans();
      nLowDrop += (offerable && c.low_support_withheld) ? 1 : 0;
      if (!isActive(c))
      {
        continue;
      }
      const bool isPlane = c.ref.model == mp2p_icp::CellModel::Plane;
      nActive++;
      nPlane += isPlane ? 1 : 0;
      const double d2 = mrpt::square(c.ref.mean.x - robotPosition.x) +
                        mrpt::square(c.ref.mean.y - robotPosition.y) +
                        mrpt::square(c.ref.mean.z - robotPosition.z);
      if (d2 < maxDist2)
      {
        nNear++;
        nNearPl += isPlane ? 1 : 0;
      }
    }
    // One row per insertion, kept whole if several maps write at once:
    std::ostringstream row;
    row << insertionCallCounter++ << '\t' << scans_inserted_ << '\t' << robotPosition.x << '\t'
        << robotPosition.y << '\t' << robotPosition.z << '\t' << n << '\t' << nGroups << '\t'
        << nNew << '\t' << cells_.size() << '\t' << nActive << '\t' << nPlane << '\t'
        << (nActive - nPlane) << '\t' << nNear << '\t' << nNearPl << '\t' << nLowDrop << '\n';
    const std::lock_guard<std::mutex> lck(insertionStreamMtx);
    *dbg << row.str();
  }
}

void VoxelStatsMap::insertScan(
    const mrpt::maps::CPointsMap& pts, const mrpt::poses::CPose3D& cloudPose,
    const mrpt::math::TPoint3D& robotPosition)
{
  const auto& xs = pts.getPointsBufferRef_x();
  const auto& ys = pts.getPointsBufferRef_y();
  const auto& zs = pts.getPointsBufferRef_z();
  const auto* rf = pts.getPointsBufferRef_uint16_field(mrpt::maps::CPointsMap::POINT_FIELD_RING_ID);
  const uint16_t* rings = (rf && rf->size() == xs.size()) ? rf->data() : nullptr;
  insertPointsAsScan(cloudPose, xs.data(), ys.data(), zs.data(), xs.size(), robotPosition, rings);
}

bool VoxelStatsMap::isLowSupportDropped(const Cell& c) const
{
  if (insertionOptions.low_support_policy == LowSupportPolicy::None)
  {
    return false;
  }
  const auto nRings = c.ringCount();
  return nRings > 0 && nRings < insertionOptions.low_support_min_rings;
}

bool VoxelStatsMap::internal_insertObservation(
    const mrpt::obs::CObservation& obs, const std::optional<const mrpt::poses::CPose3D>& robotPose)
{
  MRPT_START

  mrpt::poses::CPose3D robotPose3D;
  if (robotPose)
  {
    robotPose3D = *robotPose;
  }

  if (IS_CLASS(obs, mrpt::obs::CObservationPointCloud))
  {
    const auto& o = dynamic_cast<const mrpt::obs::CObservationPointCloud&>(obs);
    if (!o.pointcloud)
    {
      return false;
    }
    // The cloud is in the sensor frame:
    insertScan(*o.pointcloud, robotPose3D + o.sensorPose, robotPose3D.translation());
    return true;
  }

  return false;

  MRPT_END
}

// =====================================
// Frame change and merging
// =====================================

VoxelStatsMap::cells_map_t VoxelStatsMap::movedCells(
    const cells_map_t& src, const mrpt::poses::CPose3D& pose) const
{
  cells_map_t out;
  out.reserve(src.size());

  const Eigen::Matrix3d R = pose.getRotationMatrix().asEigen();

  // The identity keeps the voxels: rebuilding them from the stored float
  // offsets could move a mean lying on a voxel boundary to the next voxel.
  const bool isIdentity =
      pose.x() == 0 && pose.y() == 0 && pose.z() == 0 && R == Eigen::Matrix3d::Identity();

  for (const auto& [srcIdx, srcCell] : src)
  {
    Cell c  = srcCell;
    c.ref   = {};
    c.dirty = true;

    global_index3d_t idx = srcIdx;
    if (!isIdentity)
    {
      const auto srcCenter = globalIdxToCenter(srcIdx);

      // The new cell is the one holding the moved mean:
      double mx = 0;
      double my = 0;
      double mz = 0;
      pose.composePoint(
          srcCenter.x + srcCell.mean[0], srcCenter.y + srcCell.mean[1],
          srcCenter.z + srcCell.mean[2], mx, my, mz);
      ASSERTMSG_(
          isIndexable(mx, my, mz),
          "VoxelStatsMap: a frame change would move a cell out of the indexable range");
      idx               = coordToGlobalIdx(mx, my, mz);
      const auto center = globalIdxToCenter(idx);

      c.mean[0] = static_cast<float>(mx - center.x);
      c.mean[1] = static_cast<float>(my - center.y);
      c.mean[2] = static_cast<float>(mz - center.z);
      storeScatter(c, R * symFromUpper(srcCell.scatter) * R.transpose());

      double rx = 0;
      double ry = 0;
      double rz = 0;
      pose.composePoint(
          srcCenter.x + srcCell.rep[0], srcCenter.y + srcCell.rep[1], srcCenter.z + srcCell.rep[2],
          rx, ry, rz);
      c.rep[0] = static_cast<float>(rx - center.x);
      c.rep[1] = static_cast<float>(ry - center.y);
      c.rep[2] = static_cast<float>(rz - center.z);
      c.rep_d2 = c.rep[0] * c.rep[0] + c.rep[1] * c.rep[1] + c.rep[2] * c.rep[2];
    }

    auto [it, isNew] = out.try_emplace(idx, c);
    if (!isNew)
    {
      mergeCells(it.value(), c, true /*sameScans*/);
    }
  }
  return out;
}

void VoxelStatsMap::updateDirtyModels(cells_map_t& cells) const
{
  // One cell per task. Nothing is inserted from here on, so the cell pointers
  // stay valid:
  std::vector<std::pair<global_index3d_t, Cell*>> dirty;
  for (auto it = cells.begin(); it != cells.end(); ++it)
  {
    if (it->second.dirty)
    {
      dirty.emplace_back(it->first, &it.value());
    }
  }
#if defined(MOLA_METRIC_MAPS_USE_TBB)
  tbb::parallel_for(
      tbb::blocked_range<size_t>(0, dirty.size(), CELL_GRAIN_SIZE),
      [&](const tbb::blocked_range<size_t>& r)
      {
        for (size_t k = r.begin(); k < r.end(); k++)
        {
          updateModel(dirty[k].first, *dirty[k].second);
        }
      });
#else
  for (auto& [idx, c] : dirty)
  {
    updateModel(idx, *c);
  }
#endif
}

void VoxelStatsMap::transform_map_left_multiply(const mrpt::poses::CPose3D& b)
{
  // Built aside, models included, so a failure leaves the map as it was:
  cells_map_t moved = movedCells(cells_, b);
  updateDirtyModels(moved);
  cells_.swap(moved);
  blocks_.clear();
  invalidateCaches();
}

void VoxelStatsMap::merge_with(
    const mp2p_icp::MetricMapMergeCapable&     source,
    const std::optional<mrpt::poses::CPose3D>& otherRelativePose)
{
  const auto* src = dynamic_cast<const VoxelStatsMap*>(&source);
  ASSERTMSG_(src, "VoxelStatsMap::merge_with(): the source must be a VoxelStatsMap too");
  ASSERT_(src != this);
  ASSERTMSG_(
      src->voxel_size_ == voxel_size_,
      "VoxelStatsMap::merge_with(): both maps must have the same voxel size");

  // The changed cells are built aside, models included, so a rejected merge
  // leaves this map as it was. Source cells meeting each other saw the same
  // scans of the source map; meeting a cell of this map, they saw different
  // ones:
  cells_map_t moved =
      movedCells(src->cells_, otherRelativePose.value_or(mrpt::poses::CPose3D::Identity()));
  for (auto it = moved.begin(); it != moved.end(); ++it)
  {
    const auto dst = cells_.find(it->first);
    if (dst != cells_.end())
    {
      Cell merged = dst->second;
      mergeCells(merged, it->second, false /*sameScans*/);
      it.value() = merged;
    }
  }
  updateDirtyModels(moved);

  // The commit. Only running out of memory can interrupt it (the table may
  // grow), which leaves part of the merge in.
  invalidateCaches();
  blocks_.clear();
  for (const auto& [idx, c] : moved)
  {
    cells_.insert_or_assign(idx, c);
  }
  scans_inserted_ = saturatingAdd(scans_inserted_, src->scans_inserted_);
}

// =====================================
// Queries
// =====================================

mp2p_icp::NearestCellCapable::CellQuery VoxelStatsMap::nn_search_cell(
    const mrpt::math::TPoint3Df& p, bool neighbor_fallback) const
{
  CellQuery q;
  if (!isIndexable(p.x, p.y, p.z))
  {
    return q;
  }
  const auto idx = coordToGlobalIdx(p.x, p.y, p.z);

  if (auto it = cells_.find(idx); it != cells_.end())
  {
    q.supported = true;
    if (isActive(it->second))
    {
      q.cell = &it->second.ref;
      return q;
    }
  }
  if (!neighbor_fallback)
  {
    return q;
  }

  // The closest active neighbor, by distance to its mean, within one cell
  // diagonal of the query:
  float bestD = 3 * voxel_size_ * voxel_size_;
  for (const auto& o : neighborOffsets())
  {
    auto it = cells_.find(idx + o);
    if (it == cells_.end())
    {
      continue;
    }
    q.supported = true;
    if (!isActive(it->second))
    {
      continue;
    }
    const float d = (it->second.ref.mean - p).sqrNorm();
    if (d < bestD)
    {
      bestD           = d;
      q.cell          = &it->second.ref;
      q.from_neighbor = true;
    }
  }
  return q;
}

std::optional<VoxelStatsMap::CellStats> VoxelStatsMap::cellStats(const global_index3d_t& idx) const
{
  auto it = cells_.find(idx);
  if (it == cells_.end())
  {
    return {};
  }
  const Cell& c      = it->second;
  const auto  center = globalIdxToCenter(idx);

  CellStats s;
  s.mean           = {center.x + c.mean[0], center.y + c.mean[1], center.z + c.mean[2]};
  s.representative = {center.x + c.rep[0], center.y + c.rep[1], center.z + c.rep[2]};
  if (const auto cov = cellCovariance(c); cov)
  {
    s.cov = mrpt::math::CMatrixDouble33(*cov);
  }
  s.points = c.points;
  s.scans  = c.scans;
  s.model  = c.ref.model;
  return s;
}

void VoxelStatsMap::visitAllCells(
    const std::function<void(const global_index3d_t&, const Cell&)>& f) const
{
  for (const auto& [idx, c] : cells_)
  {
    f(idx, c);
  }
}

// =====================================
// CMetricMap interface
// =====================================

bool VoxelStatsMap::isEmpty() const { return cells_.empty(); }

std::string VoxelStatsMap::asString() const
{
  size_t planes    = 0;
  size_t gaussians = 0;
  for (const auto& [idx, c] : cells_)
  {
    if (!isActive(c))
    {
      continue;
    }
    if (c.ref.model == mp2p_icp::CellModel::Plane)
    {
      planes++;
    }
    else
    {
      gaussians++;
    }
  }
  return mrpt::format(
      "VoxelStatsMap, voxel_size=%.03f cells=%zu (active: %zu planes, %zu Gaussians) scans=%u",
      voxel_size_, cells_.size(), planes, gaussians, scans_inserted_);
}

mrpt::math::TBoundingBoxf VoxelStatsMap::boundingBox() const
{
  if (!cachedBoundingBox_)
  {
    if (cells_.empty())
    {
      cachedBoundingBox_.emplace();
      cachedBoundingBox_->min = {0, 0, 0};
      cachedBoundingBox_->max = {0, 0, 0};
    }
    else
    {
      cachedBoundingBox_ = mrpt::math::TBoundingBoxf::PlusMinusInfinity();
      const auto h       = static_cast<float>(0.5 * voxel_size_);
      for (const auto& [idx, c] : cells_)
      {
        const auto ct = globalIdxToCenter(idx).cast<float>();
        cachedBoundingBox_->updateWithPoint({ct.x - h, ct.y - h, ct.z - h});
        cachedBoundingBox_->updateWithPoint({ct.x + h, ct.y + h, ct.z + h});
      }
    }
  }
  return *cachedBoundingBox_;
}

const mrpt::maps::CSimplePointsMap* VoxelStatsMap::getAsSimplePointsMap() const
{
  const std::pair<uint32_t, uint32_t> thresholds{
      effectiveMinScans(), insertionOptions.min_points_active};
  if (!cachedPoints_ || cachedPointsThresholds_ != thresholds)
  {
    cachedPointsThresholds_ = thresholds;
    cachedPoints_           = mrpt::maps::CSimplePointsMap::Create();
    cachedPoints_->reserve(cells_.size());
    for (const auto& [idx, c] : cells_)
    {
      if (isActive(c))
      {
        cachedPoints_->insertPointFast(c.ref.mean.x, c.ref.mean.y, c.ref.mean.z);
      }
    }
    cachedPoints_->mark_as_modified();
  }
  return cachedPoints_.get();
}

void VoxelStatsMap::getVisualizationInto(mrpt::viz::CSetOfObjects& outObj) const
{
  if (!genericMapParams.enableSaveAs3DObject)
  {
    return;
  }

  auto obj = mrpt::viz::CPointCloudColoured::Create();
  obj->setPointSize(renderOptions.point_size);
  for (const auto& [idx, c] : cells_)
  {
    if (!isActive(c))
    {
      continue;
    }
    const auto& col = c.ref.model == mp2p_icp::CellModel::Plane ? renderOptions.plane_color
                                                                : renderOptions.gaussian_color;
    obj->push_back(c.ref.mean.x, c.ref.mean.y, c.ref.mean.z, col.R, col.G, col.B);
  }
  outObj.insert(obj);
}

void VoxelStatsMap::saveMetricMapRepresentationToFile(const std::string& filNamePrefix) const
{
  getAsSimplePointsMap()->saveMetricMapRepresentationToFile(filNamePrefix + "_cells");
}

double VoxelStatsMap::internal_computeObservationLikelihood(
    [[maybe_unused]] const mrpt::obs::CObservation& obs,
    [[maybe_unused]] const mrpt::poses::CPose3D&    takenFrom) const
{
  return 0;
}

bool VoxelStatsMap::internal_canComputeObservationLikelihood(
    [[maybe_unused]] const mrpt::obs::CObservation& obs) const
{
  return false;
}

// =====================================
// Options
// =====================================

std::map<std::string, mrpt::config::CLoadableOptions*> VoxelStatsMap::optionsByName()
{
  return {
      {"creationOptions", &creationOptions},
      {"insertionOptions", &insertionOptions},
      {"renderOptions", &renderOptions},
  };
}

bool VoxelStatsMap::trySetCreationOptions(
    const mrpt::config::CConfigFileBase& cfg, const std::string& section)
{
  TCreationOptions newOpts = creationOptions;
  newOpts.loadFromConfigFile(cfg, section);
  if (newOpts.voxel_size != creationOptions.voxel_size)
  {
    if (!isEmpty())
    {
      return false;
    }
    setVoxelProperties(newOpts.voxel_size);
  }
  return true;
}

void VoxelStatsMap::TCreationOptions::loadFromConfigFile(
    const mrpt::config::CConfigFileBase& c, const std::string& s)
{
  MRPT_LOAD_CONFIG_VAR(voxel_size, float, c, s);
}

void VoxelStatsMap::TCreationOptions::dumpToTextStream(std::ostream& out) const
{
  out << "\n------ [VoxelStatsMap::TCreationOptions] ------- \n\n";
  LOADABLEOPTS_DUMP_VAR(voxel_size, float);
}

void VoxelStatsMap::TInsertionOptions::loadFromConfigFile(
    const mrpt::config::CConfigFileBase& c, const std::string& s)
{
  MRPT_LOAD_CONFIG_VAR(equal_weight_per_scan, bool, c, s);
  min_scans_active = static_cast<uint32_t>(
      std::max(1, c.read_int(s, "min_scans_active", static_cast<int>(min_scans_active))));
  min_points_active = static_cast<uint32_t>(
      std::max(2, c.read_int(s, "min_points_active", static_cast<int>(min_points_active))));
  MRPT_LOAD_CONFIG_VAR(plane_max_thickness, double, c, s);
  MRPT_LOAD_CONFIG_VAR(plane_min_ratio, double, c, s);
  MRPT_LOAD_CONFIG_VAR(max_scans_per_cell, double, c, s);
  MRPT_LOAD_CONFIG_VAR(remove_cells_farther_than, double, c, s);
  max_cells = static_cast<uint64_t>(c.read_double(s, "max_cells", static_cast<double>(max_cells)));

  const std::string pol = c.read_string(s, "low_support_policy", "", false);
  if (pol == "none")
  {
    low_support_policy = LowSupportPolicy::None;
  }
  else if (pol == "drop")
  {
    low_support_policy = LowSupportPolicy::Drop;
  }
  else if (!pol.empty())
  {
    THROW_EXCEPTION_FMT("VoxelStatsMap: unknown low_support_policy '%s' (none, drop)", pol.c_str());
  }
  low_support_min_rings = static_cast<uint32_t>(
      std::max(1, c.read_int(s, "low_support_min_rings", static_cast<int>(low_support_min_rings))));
}

void VoxelStatsMap::TInsertionOptions::dumpToTextStream(std::ostream& out) const
{
  out << "\n------ [VoxelStatsMap::TInsertionOptions] ------- \n\n";
  LOADABLEOPTS_DUMP_VAR(equal_weight_per_scan, bool);
  out << mrpt::format("min_scans_active = %u\n", min_scans_active);
  out << mrpt::format("min_points_active = %u\n", min_points_active);
  LOADABLEOPTS_DUMP_VAR(plane_max_thickness, double);
  LOADABLEOPTS_DUMP_VAR(plane_min_ratio, double);
  LOADABLEOPTS_DUMP_VAR(max_scans_per_cell, double);
  LOADABLEOPTS_DUMP_VAR(remove_cells_farther_than, double);
  out << mrpt::format("max_cells = %lu\n", static_cast<unsigned long>(max_cells));
  out << mrpt::format(
      "low_support_policy = %s\n", low_support_policy == LowSupportPolicy::Drop ? "drop" : "none");
  out << mrpt::format("low_support_min_rings = %u\n", low_support_min_rings);
}

void VoxelStatsMap::TInsertionOptions::writeToStream(mrpt::serialization::CArchive& out) const
{
  const int8_t version = 1;
  out << version;
  out << equal_weight_per_scan << min_scans_active << min_points_active << plane_max_thickness
      << plane_min_ratio << max_scans_per_cell << remove_cells_farther_than << max_cells;
  out << static_cast<uint8_t>(low_support_policy) << low_support_min_rings;
}

void VoxelStatsMap::TInsertionOptions::readFromStream(mrpt::serialization::CArchive& in)
{
  int8_t version = 0;
  in >> version;
  switch (version)
  {
    case 0:
    case 1:
      in >> equal_weight_per_scan >> min_scans_active >> min_points_active >> plane_max_thickness >>
          plane_min_ratio >> max_scans_per_cell >> remove_cells_farther_than >> max_cells;
      // Older streams predate the low-support options: their defaults.
      low_support_policy    = LowSupportPolicy::None;
      low_support_min_rings = 2;
      if (version >= 1)
      {
        uint8_t pol = 0;
        in >> pol >> low_support_min_rings;
        ASSERT_LE_(pol, static_cast<uint8_t>(LowSupportPolicy::Drop));
        low_support_policy = static_cast<LowSupportPolicy>(pol);
      }
      break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  }
}

void VoxelStatsMap::TRenderOptions::loadFromConfigFile(
    const mrpt::config::CConfigFileBase& c, const std::string& s)
{
  MRPT_LOAD_CONFIG_VAR(point_size, float, c, s);
  MRPT_LOAD_CONFIG_VAR(plane_color.R, float, c, s);
  MRPT_LOAD_CONFIG_VAR(plane_color.G, float, c, s);
  MRPT_LOAD_CONFIG_VAR(plane_color.B, float, c, s);
  MRPT_LOAD_CONFIG_VAR(gaussian_color.R, float, c, s);
  MRPT_LOAD_CONFIG_VAR(gaussian_color.G, float, c, s);
  MRPT_LOAD_CONFIG_VAR(gaussian_color.B, float, c, s);
}

void VoxelStatsMap::TRenderOptions::dumpToTextStream(std::ostream& out) const
{
  out << "\n------ [VoxelStatsMap::TRenderOptions] ------- \n\n";
  LOADABLEOPTS_DUMP_VAR(point_size, float);
  LOADABLEOPTS_DUMP_VAR(plane_color.R, float);
  LOADABLEOPTS_DUMP_VAR(plane_color.G, float);
  LOADABLEOPTS_DUMP_VAR(plane_color.B, float);
  LOADABLEOPTS_DUMP_VAR(gaussian_color.R, float);
  LOADABLEOPTS_DUMP_VAR(gaussian_color.G, float);
  LOADABLEOPTS_DUMP_VAR(gaussian_color.B, float);
}

void VoxelStatsMap::TRenderOptions::writeToStream(mrpt::serialization::CArchive& out) const
{
  const int8_t version = 0;
  out << version;
  out << point_size << plane_color.R << plane_color.G << plane_color.B << gaussian_color.R
      << gaussian_color.G << gaussian_color.B;
}

void VoxelStatsMap::TRenderOptions::readFromStream(mrpt::serialization::CArchive& in)
{
  int8_t version = 0;
  in >> version;
  switch (version)
  {
    case 0:
      in >> point_size >> plane_color.R >> plane_color.G >> plane_color.B >> gaussian_color.R >>
          gaussian_color.G >> gaussian_color.B;
      break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  }
}
