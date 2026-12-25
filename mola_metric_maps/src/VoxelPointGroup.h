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
  std::size_t k     = 0;
  std::size_t found = 0;
  float       bound = 0;  //!< only points closer than this are of interest
  uint32_t*   slots = nullptr;
  float*      dists = nullptr;
};

namespace  // one copy per translation unit, on purpose: see the note above
{
inline void addNeighbor(KnnState& s, uint32_t slot, float d2)
{
  // When full, the last one drops out.
  std::size_t j = s.found < s.k ? s.found++ : s.k - 1;
  while (j > 0 && s.dists[j - 1] > d2)
  {
    s.dists[j] = s.dists[j - 1];
    s.slots[j] = s.slots[j - 1];
    j--;
  }
  s.dists[j] = d2;
  s.slots[j] = slot;
  if (s.found == s.k)
  {
    s.bound = s.dists[s.k - 1];
  }
}
}  // namespace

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
