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
 * @note   Compiled with -mavx, and without fused operations: they would change the distances.
 */

#include "VoxelPointGroup.h"

#if defined(MOLA_METRIC_MAPS_HAS_AVX)

#include <immintrin.h>

using namespace mola::internal;

namespace
{
constexpr std::size_t N = VoxelPointGroup::SIZE;

/** Sorted insertion, after any equal distance. When full, the last one drops out.
 *
 *  Without branches that depend on the distances, which cannot be predicted: they
 *  are what most of the time of a search of several neighbors went into.
 */
void addNeighbor(KnnState& s, uint32_t slot, float d2)
{
  float* dists = s.dists + KnnState::PADDING;
  float* slots = reinterpret_cast<float*>(s.slots + KnnState::PADDING);

  const std::size_t last   = s.found < s.k ? s.found++ : s.k - 1;
  const std::size_t blocks = last / N + 1;

  // Its position, as the number of distances not above it:
  const __m256 newDist = _mm256_set1_ps(d2);
  __m256       count   = _mm256_setzero_ps();
  for (std::size_t b = 0; b < blocks; b++)
  {
    const __m256 isBefore = _mm256_cmp_ps(_mm256_load_ps(dists + N * b), newDist, _CMP_LE_OQ);
    count                 = _mm256_add_ps(count, _mm256_and_ps(isBefore, _mm256_set1_ps(1.0f)));
  }
  const __m128 half = _mm_add_ps(_mm256_castps256_ps128(count), _mm256_extractf128_ps(count, 1));
  const __m128 pair = _mm_add_ps(half, _mm_movehl_ps(half, half));
  const __m128 sum  = _mm_add_ss(pair, _mm_shuffle_ps(pair, pair, 1));

  const __m256 position = _mm256_set1_ps(_mm_cvtss_f32(sum));
  const __m256 newSlot  = _mm256_castsi256_ps(_mm256_set1_epi32(static_cast<int>(slot)));

  // Move the elements from it on by one, starting from the end:
  const __m256 ramp = _mm256_setr_ps(0, 1, 2, 3, 4, 5, 6, 7);
  for (std::size_t b = blocks; b-- > 0;)
  {
    const __m256 index    = _mm256_add_ps(ramp, _mm256_set1_ps(static_cast<float>(N * b)));
    const __m256 isBefore = _mm256_cmp_ps(index, position, _CMP_LT_OQ);
    const __m256 isNew    = _mm256_cmp_ps(index, position, _CMP_EQ_OQ);

    const auto shift = [&](float* v, __m256 newValue)
    {
      v += N * b;
      const __m256 moved = _mm256_blendv_ps(_mm256_loadu_ps(v - 1), _mm256_load_ps(v), isBefore);
      _mm256_store_ps(v, _mm256_blendv_ps(moved, newValue, isNew));
    };
    shift(dists, newDist);
    shift(slots, newSlot);
  }

  if (s.found == s.k)
  {
    s.bound = dists[s.k - 1];
  }
}

void setNearest(KnnState& s, uint32_t slot, float d2)
{
  s.dists[KnnState::PADDING] = d2;
  s.slots[KnnState::PADDING] = slot;
  s.found                    = 1;
  s.bound                    = d2;
}
}  // namespace

void mola::internal::scanGroups_avx(
    const VoxelPointGroup* groups, std::size_t n, const float q[3], KnnState& state)
{
  const __m256 qx = _mm256_set1_ps(q[0]);
  const __m256 qy = _mm256_set1_ps(q[1]);
  const __m256 qz = _mm256_set1_ps(q[2]);

  alignas(32) float d2[N];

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
      if ((near & 1U) == 0 || !(d2[i] < state.bound))
      {
        continue;
      }
      if (state.k == 1)
      {
        setNearest(state, p.slot[i], d2[i]);
      }
      else
      {
        addNeighbor(state, p.slot[i], d2[i]);
      }
    }
  }
}

#endif
