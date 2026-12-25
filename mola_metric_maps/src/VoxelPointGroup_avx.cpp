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
 * @file   VoxelPointGroup_avx.cpp
 * @brief  Distance scans over groups of points, for processors with AVX
 * @author Jose Luis Blanco Claraco
 * @date   Dec 25, 2026
 * @note   Compiled with -mavx, and without FMA: it would change the distances.
 */

#include "VoxelPointGroup.h"

#if defined(MOLA_METRIC_MAPS_HAS_AVX)

#include <immintrin.h>

void mola::internal::scanGroups_avx(
    const VoxelPointGroup* groups, std::size_t n, const float q[3], KnnState& state)
{
  const __m256 qx = _mm256_set1_ps(q[0]);
  const __m256 qy = _mm256_set1_ps(q[1]);
  const __m256 qz = _mm256_set1_ps(q[2]);

  alignas(32) float d2[VoxelPointGroup::SIZE];

  for (std::size_t g = 0; g < n; g++)
  {
    const VoxelPointGroup& p = groups[g];

    const __m256 dx = _mm256_sub_ps(_mm256_load_ps(p.x), qx);
    const __m256 dy = _mm256_sub_ps(_mm256_load_ps(p.y), qy);
    const __m256 dz = _mm256_sub_ps(_mm256_load_ps(p.z), qz);
    const __m256 d  = _mm256_add_ps(
         _mm256_add_ps(_mm256_mul_ps(dx, dx), _mm256_mul_ps(dy, dy)), _mm256_mul_ps(dz, dz));

    auto near = static_cast<unsigned>(
        _mm256_movemask_ps(_mm256_cmp_ps(d, _mm256_set1_ps(state.bound), _CMP_LT_OQ)));
    if (near == 0)
    {
      continue;
    }
    _mm256_store_ps(d2, d);
    for (std::size_t i = 0; near != 0; i++, near >>= 1U)
    {
      // The bound may have shrunk since the comparison above:
      if ((near & 1U) != 0 && d2[i] < state.bound)
      {
        addNeighbor(state, p.slot[i], d2[i]);
      }
    }
  }
}

#endif
