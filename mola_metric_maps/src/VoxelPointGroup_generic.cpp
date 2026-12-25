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
 * @file   VoxelPointGroup_generic.cpp
 * @brief  Distance scans over groups of points, for any processor
 * @author Jose Luis Blanco Claraco
 * @date   Dec 25, 2026
 */

#include <limits>

#include "VoxelPointGroup.h"

#if defined(__SSE2__)
#include <emmintrin.h>
#endif

using namespace mola::internal;

namespace
{
constexpr std::size_t N = VoxelPointGroup::SIZE;

/// Sorted insertion, after any equal distance. When full, the last one drops out.
void addNeighbor(KnnState& s, uint32_t slot, float d2)
{
  float*    dists = s.dists + KnnState::PADDING;
  uint32_t* slots = s.slots + KnnState::PADDING;

  std::size_t j = s.found < s.k ? s.found++ : s.k - 1;
  while (j > 0 && dists[j - 1] > d2)
  {
    dists[j] = dists[j - 1];
    slots[j] = slots[j - 1];
    j--;
  }
  dists[j] = d2;
  slots[j] = slot;
  if (s.found == s.k)
  {
    s.bound = dists[s.k - 1];
  }
}
}  // namespace

void KnnState::reset(float maxSquaredDistance)
{
  found = 0;
  bound = maxSquaredDistance;
  for (std::size_t i = 0; i < PADDING + k + PADDING; i++)
  {
    dists[i] = std::numeric_limits<float>::infinity();
    slots[i] = 0;
  }
}

void mola::internal::scanGroups_generic(
    const VoxelPointGroup* groups, std::size_t n, const float q[3], KnnState& state)
{
  alignas(16) float d2[N];

  for (std::size_t g = 0; g < n; g++)
  {
    const VoxelPointGroup& p = groups[g];

    // Vectorized by the compiler with the baseline instructions of each architecture:
    for (std::size_t i = 0; i < N; i++)
    {
      const float dx = p.x[i] - q[0];
      const float dy = p.y[i] - q[1];
      const float dz = p.z[i] - q[2];
      d2[i]          = dx * dx + dy * dy + dz * dz;
    }
#if defined(__SSE2__)
    // Most groups have no point close enough:
    const __m128 bound = _mm_set1_ps(state.bound);
    if (_mm_movemask_ps(_mm_or_ps(
            _mm_cmplt_ps(_mm_load_ps(d2), bound), _mm_cmplt_ps(_mm_load_ps(d2 + 4), bound))) == 0)
    {
      continue;
    }
#endif
    for (std::size_t i = 0; i < N; i++)
    {
      if (d2[i] < state.bound)
      {
        addNeighbor(state, p.slot[i], d2[i]);
      }
    }
  }
}
