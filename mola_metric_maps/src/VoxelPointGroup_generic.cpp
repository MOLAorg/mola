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

#include "VoxelPointGroup.h"

#if defined(__SSE2__)
#include <emmintrin.h>
#endif

void mola::internal::scanGroups_generic(
    const VoxelPointGroup* groups, std::size_t n, const float q[3], KnnState& state)
{
  constexpr std::size_t N = VoxelPointGroup::SIZE;

  alignas(16) float d2[N];

#if defined(__SSE2__)
  const __m128 qx = _mm_set1_ps(q[0]);
  const __m128 qy = _mm_set1_ps(q[1]);
  const __m128 qz = _mm_set1_ps(q[2]);
#endif

  for (std::size_t g = 0; g < n; g++)
  {
    const VoxelPointGroup& p = groups[g];

#if defined(__SSE2__)
    const auto half = [&](std::size_t first)
    {
      const __m128 dx = _mm_sub_ps(_mm_load_ps(p.x + first), qx);
      const __m128 dy = _mm_sub_ps(_mm_load_ps(p.y + first), qy);
      const __m128 dz = _mm_sub_ps(_mm_load_ps(p.z + first), qz);
      return _mm_add_ps(_mm_add_ps(_mm_mul_ps(dx, dx), _mm_mul_ps(dy, dy)), _mm_mul_ps(dz, dz));
    };
    const __m128 lo    = half(0);
    const __m128 hi    = half(4);
    const __m128 bound = _mm_set1_ps(state.bound);
    const int    near =
        _mm_movemask_ps(_mm_cmplt_ps(lo, bound)) | (_mm_movemask_ps(_mm_cmplt_ps(hi, bound)) << 4);
    if (near == 0)
    {
      continue;
    }
    _mm_store_ps(d2, lo);
    _mm_store_ps(d2 + 4, hi);
#else
    for (std::size_t i = 0; i < N; i++)
    {
      const float dx = p.x[i] - q[0];
      const float dy = p.y[i] - q[1];
      const float dz = p.z[i] - q[2];
      d2[i]          = dx * dx + dy * dy + dz * dz;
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
