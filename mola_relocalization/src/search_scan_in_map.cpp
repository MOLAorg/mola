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
 * @file   search_scan_in_map.cpp
 * @brief  Coarse search of the pose of a scan in a map of points
 * @author Jose Luis Blanco Claraco
 * @date   Dec 27, 2026
 */

#include <mola_relocalization/relocalization.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/math/wrap2pi.h>
#include <mrpt/poses/CPose3D.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <set>
#include <utility>
#include <vector>

namespace
{
/// Steps to cover a length: limited, so that the number of cells of any grid fits in 64 bits.
int steps_to_cover(double length, double step)
{
  constexpr double MAX_STEPS = 30'000;
  const double     n         = std::ceil(length / step);
  ASSERTMSG_(
      n >= 0 && n <= MAX_STEPS, "The region to search is too large for the size of its steps");
  return static_cast<int>(n);
}

/// Voxels, in a box around a point, that hold some point of the map
class OccupancyGrid
{
 public:
  /// Sizes in voxels, to each side of the center
  OccupancyGrid(const mrpt::math::TPoint3D& center, int half_xy, int half_z, double voxel_size)
      : inv_(1.0 / voxel_size),
        n_(2 * half_xy + 1),
        nz_(2 * half_z + 1),
        x0_(center.x - 0.5 * n_ * voxel_size),
        y0_(center.y - 0.5 * n_ * voxel_size),
        z0_(center.z - 0.5 * nz_ * voxel_size),
        cells_(static_cast<size_t>(n_) * n_ * nz_, 0)
  {
  }

  int ix(double x) const { return static_cast<int>(std::floor((x - x0_) * inv_)); }
  int iy(double y) const { return static_cast<int>(std::floor((y - y0_) * inv_)); }
  int iz(double z) const { return static_cast<int>(std::floor((z - z0_) * inv_)); }

  /// Consecutive cells along x. The indices must be inside the grid.
  const uint8_t* row(int x, int y, int z) const { return &cells_[index(x, y, z)]; }

  /// Marks the voxel of a point, and those above and below it
  void insert(double x, double y, double z)
  {
    // Compared as doubles: far points may not fit in an int
    const double fx = std::floor((x - x0_) * inv_);
    const double fy = std::floor((y - y0_) * inv_);
    const double fz = std::floor((z - z0_) * inv_);
    if (!(fx >= 0 && fx < n_ && fy >= 0 && fy < n_ && fz >= -1 && fz <= nz_))
    {
      return;
    }
    const int cx = static_cast<int>(fx);
    const int cy = static_cast<int>(fy);
    const int cz = static_cast<int>(fz);
    for (int k = std::max(0, cz - 1); k <= std::min(nz_ - 1, cz + 1); k++)
    {
      cells_[index(cx, cy, k)] = 1;
    }
  }

 private:
  size_t index(int x, int y, int z) const { return (static_cast<size_t>(z) * n_ + y) * n_ + x; }

  double               inv_;
  int                  n_;
  int                  nz_;
  double               x0_;
  double               y0_;
  double               z0_;
  std::vector<uint8_t> cells_;
};

/// The first point in each voxel, in the same order
std::vector<mrpt::math::TPoint3D> one_per_voxel(
    const std::vector<mrpt::math::TPoint3D>& points, double voxel_size)
{
  const auto cell = [voxel_size](double v) { return static_cast<int>(std::floor(v / voxel_size)); };

  std::set<std::array<int, 3>>      occupied;
  std::vector<mrpt::math::TPoint3D> out;
  for (const auto& p : points)
  {
    if (occupied.insert({cell(p.x), cell(p.y), cell(p.z)}).second)
    {
      out.push_back(p);
    }
  }
  return out;
}

/// The points of the scan to look for, with the tilt of the central pose applied
std::vector<mrpt::math::TPoint3D> points_to_match(
    const mrpt::maps::CPointsMap& scan, const mrpt::math::TPose3D& center,
    const mola::ScanSearchParameters& params)
{
  const auto tilt = mrpt::poses::CPose3D::FromYawPitchRoll(0, center.pitch, center.roll);

  std::vector<mrpt::math::TPoint3D> all;
  std::vector<double>               heights;
  for (size_t i = 0; i < scan.size(); i++)
  {
    mrpt::math::TPoint3Df p;
    scan.getPointFast(i, p.x, p.y, p.z);
    const auto q = tilt.composePoint(mrpt::math::TPoint3D(p));
    // (written so that NaNs are skipped, too)
    if (!(std::hypot(q.x, q.y) < params.max_range) || !(std::abs(q.z) < params.max_height))
    {
      continue;
    }
    all.push_back(q);
    heights.push_back(q.z);
  }
  if (all.empty())
  {
    return all;
  }

  const auto low = heights.begin() + static_cast<std::ptrdiff_t>(heights.size() / 10);
  std::nth_element(heights.begin(), low, heights.end());
  const double min_height = *low + params.ground_height;

  std::vector<mrpt::math::TPoint3D> above;
  std::copy_if(
      all.begin(), all.end(), std::back_inserter(above),
      [&](const auto& q) { return q.z > min_height; });

  constexpr size_t MIN_POINTS = 100;
  auto             chosen     = one_per_voxel(above, params.voxel_size);
  if (chosen.size() < MIN_POINTS)
  {
    chosen = one_per_voxel(all, params.voxel_size);
  }

  const size_t                      n = std::min(params.max_points, chosen.size());
  std::vector<mrpt::math::TPoint3D> out(n);
  for (size_t i = 0; i < n; i++)
  {
    out[i] = chosen[i * chosen.size() / n];
  }
  return out;
}

/// The grid of poses: linear indices, with x as the fastest one, then y, z, and yaw.
struct PoseGrid
{
  // The voxels of the map are widened by one up and down:
  static constexpr int STEP_Z = 2;

  explicit PoseGrid(const mola::ScanSearchParameters& p)
      : nxy(steps_to_cover(p.half_xy, p.voxel_size)),
        nz(steps_to_cover(p.half_z, STEP_Z * p.voxel_size)),
        nyaw(steps_to_cover(p.half_yaw, p.yaw_step))
  {
  }

  int nxy;  // Steps to each side of the central pose
  int nz;
  int nyaw;

  size_t side() const { return static_cast<size_t>(2 * nxy + 1); }
  size_t slice() const { return side() * side(); }
  size_t size() const { return slice() * (2 * nz + 1) * (2 * nyaw + 1); }

  struct Shift
  {
    int x   = 0;  // [voxels]
    int y   = 0;
    int z   = 0;
    int yaw = 0;  // [steps]

    int64_t squared_distance() const
    {
      return static_cast<int64_t>(x) * x + static_cast<int64_t>(y) * y +
             static_cast<int64_t>(z) * z;
    }
  };
  Shift shift(size_t index) const
  {
    Shift s;
    s.x = static_cast<int>(index % side()) - nxy;
    index /= side();
    s.y = static_cast<int>(index % side()) - nxy;
    index /= side();
    s.z = STEP_Z * (static_cast<int>(index % (2 * nz + 1)) - nz);
    index /= 2 * nz + 1;
    s.yaw = static_cast<int>(index) - nyaw;
    return s;
  }
};

/// Number of points of the scan on the map, for each pose
std::vector<uint16_t> count_hits(
    const OccupancyGrid& grid, const PoseGrid& poses, const mrpt::math::TPose3D& center,
    const std::vector<mrpt::math::TPoint3D>& points, double yaw_step)
{
  std::vector<uint16_t> hits(poses.size(), 0);
  const size_t          side  = poses.side();
  uint16_t*             slice = hits.data();
  for (int k = -poses.nyaw; k <= poses.nyaw; k++)
  {
    const double c = std::cos(center.yaw + k * yaw_step);
    const double s = std::sin(center.yaw + k * yaw_step);
    for (int kz = -poses.nz; kz <= poses.nz; kz++, slice += poses.slice())
    {
      for (const auto& p : points)
      {
        const int x = grid.ix(center.x + c * p.x - s * p.y) - poses.nxy;
        const int y = grid.iy(center.y + s * p.x + c * p.y) - poses.nxy;
        const int z = grid.iz(center.z + p.z) + PoseGrid::STEP_Z * kz;
        for (size_t dy = 0; dy < side; dy++)
        {
          const uint8_t* from = grid.row(x, y + static_cast<int>(dy), z);
          uint16_t*      to   = slice + dy * side;
          for (size_t dx = 0; dx < side; dx++)
          {
            to[dx] = static_cast<uint16_t>(to[dx] + from[dx]);
          }
        }
      }
    }
  }
  return hits;
}

/// ScanSearchParameters::loss_per_meter, in points of the scan, for each position of the grid
std::vector<double> position_losses(
    const PoseGrid& poses, const mrpt::math::TPose3D& center,
    const mola::ScanSearchParameters& params, size_t point_count)
{
  std::vector<double> losses(poses.slice() * (2 * poses.nz + 1), 0);
  if (!params.expected_position || params.loss_per_meter <= 0)
  {
    return losses;
  }
  const double k = params.loss_per_meter * static_cast<double>(point_count);
  for (size_t i = 0; i < losses.size(); i++)
  {
    const auto                 s = poses.shift(i);
    const mrpt::math::TPoint3D d(
        s.x * params.voxel_size, s.y * params.voxel_size, s.z * params.voxel_size);
    losses[i] = k * (center.translation() + d - *params.expected_position).norm();
  }
  return losses;
}
}  // namespace

auto mola::search_scan_in_map(
    const std::vector<const mrpt::maps::CPointsMap*>& map, const mrpt::maps::CPointsMap& scan,
    const mrpt::math::TPose3D& center, const ScanSearchParameters& params)
    -> std::vector<ScanSearchResult>
{
  ASSERT_GT_(params.voxel_size, 0);
  ASSERT_GT_(params.yaw_step, 0);
  ASSERT_GE_(params.half_xy, 0);
  ASSERT_GE_(params.half_z, 0);
  ASSERT_GE_(params.half_yaw, 0);
  ASSERT_GE_(params.max_range, 0);
  ASSERT_GE_(params.max_height, 0);
  ASSERT_LE_(params.max_points, static_cast<size_t>(UINT16_MAX));  // the type of the counters

  const PoseGrid poses(params);

  // With room for all the points at all the poses, whose range is rounded up to whole steps:
  const double margin_xy = 2 * params.voxel_size;
  const double margin_z  = (PoseGrid::STEP_Z + 1) * params.voxel_size;
  const int    grid_xy =
      steps_to_cover(params.half_xy + params.max_range + margin_xy, params.voxel_size);
  const int grid_z =
      steps_to_cover(params.half_z + params.max_height + margin_z, params.voxel_size);

  const auto points = points_to_match(scan, center, params);
  if (points.empty())
  {
    return {};
  }

  OccupancyGrid grid(center.translation(), grid_xy, grid_z, params.voxel_size);
  for (const auto* layer : map)
  {
    ASSERT_(layer);
    const auto& xs = layer->getPointsBufferRef_x();
    const auto& ys = layer->getPointsBufferRef_y();
    const auto& zs = layer->getPointsBufferRef_z();
    for (size_t i = 0; i < xs.size(); i++)
    {
      grid.insert(xs[i], ys[i], zs[i]);
    }
  }

  const auto hits = count_hits(grid, poses, center, points, params.yaw_step);

  // The score of a pose, in points of the scan:
  const auto losses = position_losses(poses, center, params, points.size());
  const auto score  = [&](size_t index)
  { return std::max(0.0, static_cast<double>(hits[index]) - losses[index % losses.size()]); };

  std::vector<size_t> histogram(points.size() + 1, 0);  // of its integer part
  for (size_t i = 0; i < hits.size(); i++)
  {
    histogram[static_cast<size_t>(score(i))]++;
  }

  // Best poses first. Only as many as needed are sorted: those with at least `min_score`.
  std::vector<ScanSearchResult> out;
  size_t                        min_score = histogram.size();
  size_t                        max_score = histogram.size();
  size_t                        max_count = 10'000;
  while (out.size() < params.max_results && min_score > 0)
  {
    max_score    = min_score;  // those with this many or more are done
    size_t count = 0;
    while (min_score > 0 && count < max_count)
    {
      min_score--;
      count += histogram[min_score];
    }
    max_count *= 10;

    struct Cell
    {
      size_t          index = 0;
      double          score = 0;
      PoseGrid::Shift shift;
    };
    std::vector<Cell> cells;
    cells.reserve(count);
    for (size_t i = 0; i < hits.size(); i++)
    {
      const double sc  = score(i);
      const auto   bin = static_cast<size_t>(sc);
      if (bin >= min_score && bin < max_score)
      {
        cells.push_back({i, sc, poses.shift(i)});
      }
    }
    // With the same score, the closest to the center, first in position and then in yaw:
    const auto yaw_distance = [&](const Cell& c)
    { return std::abs(mrpt::math::wrapToPi(c.shift.yaw * params.yaw_step)); };
    std::stable_sort(
        cells.begin(), cells.end(),
        [&](const Cell& a, const Cell& b)
        {
          if (a.score != b.score)
          {
            return a.score > b.score;
          }
          return std::make_pair(a.shift.squared_distance(), yaw_distance(a)) <
                 std::make_pair(b.shift.squared_distance(), yaw_distance(b));
        });

    for (const auto& cell : cells)
    {
      if (out.size() >= params.max_results)
      {
        break;
      }
      ScanSearchResult r;
      r.pose = center;
      r.pose.x += cell.shift.x * params.voxel_size;
      r.pose.y += cell.shift.y * params.voxel_size;
      r.pose.z += cell.shift.z * params.voxel_size;
      r.pose.yaw = mrpt::math::wrapToPi(center.yaw + cell.shift.yaw * params.yaw_step);
      r.overlap  = static_cast<double>(hits[cell.index]) / static_cast<double>(points.size());
      r.score    = cell.score / static_cast<double>(points.size());

      const bool known = std::any_of(
          out.begin(), out.end(),
          [&](const ScanSearchResult& o)
          {
            return std::hypot(o.pose.x - r.pose.x, o.pose.y - r.pose.y) < params.min_distance &&
                   std::abs(mrpt::math::wrapToPi(o.pose.yaw - r.pose.yaw)) <
                       params.min_yaw_distance;
          });
      if (!known)
      {
        out.push_back(r);
      }
    }
  }
  return out;
}
