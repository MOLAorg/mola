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
 * @file   VoxelPointGroup.h
 * @brief  Points stored by groups, and distance scans over them
 * @author Jose Luis Blanco Claraco
 * @date   Dec 25, 2026
 */
#pragma once

// Included from translation units built for different instruction sets: no
// standard or Eigen header with inline functions may be added here, nor inline
// functions with external linkage: the linker could keep the copy that only
// runs on newer processors.
#include <cstddef>
#include <cstdint>

// The distances computed in different source files must be rounded in the same
// way, so no fused multiply-add. The other compilers get a flag for this.
#if defined(_MSC_VER)
#pragma fp_contract(off)
#endif

namespace mola::internal
{
/** Eight points, coordinate by coordinate. The lanes not in use hold NaN
 *  coordinates, which are never closer than any bound. */
struct alignas(32) VoxelPointGroup
{
  static constexpr std::size_t SIZE = 8;

  float    x[SIZE];
  float    y[SIZE];
  float    z[SIZE];
  uint32_t slot[SIZE];
};

/** The k closest points found so far, closest first. Equal distances keep the
 *  order in which they were found. */
struct KnnState
{
  /// Largest `k` supported.
  static constexpr std::size_t MAX_K = 64;

  /// Elements before the first one and after the last one which may be read, or
  /// written with values of no interest.
  static constexpr std::size_t PADDING = VoxelPointGroup::SIZE;

  std::size_t k     = 0;  //!< from 1 to MAX_K
  std::size_t found = 0;
  float       bound = 0;  //!< only points closer than this are of interest

  /// The elements not in use hold an infinite distance. Set by reset().
  alignas(32) float dists[PADDING + MAX_K + PADDING];
  alignas(32) uint32_t slots[PADDING + MAX_K + PADDING];

  void reset(float maxSquaredDistance);
};

/** Updates `state` with the points of `n` groups, in their order: the outcome is
 *  that of testing one point after another. Squared distances are evaluated in
 *  float as (dx*dx + dy*dy) + dz*dz in all versions, hence are the same. */
using scan_groups_t =
    void (*)(const VoxelPointGroup* groups, std::size_t n, const float q[3], KnnState& state);

void scanGroups_generic(
    const VoxelPointGroup* groups, std::size_t n, const float q[3], KnnState& state);

/// Only to be called if the processor supports AVX. Not defined for other architectures.
void scanGroups_avx(
    const VoxelPointGroup* groups, std::size_t n, const float q[3], KnnState& state);

}  // namespace mola::internal
