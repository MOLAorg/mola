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
 * @file   MatchingDistanceProfileCompat.h
 * @brief  mola::MatchingDistanceProfile, an alias of mp2p_icp::MatchingDistanceProfile
 * @author Jose Luis Blanco Claraco
 * @date   Aug 11, 2026
 */
#pragma once

#include <mp2p_icp/MatchingDistanceProfile.h>

namespace mola
{
/** Kept for code written against this alias. */
using MatchingDistanceProfile = mp2p_icp::MatchingDistanceProfile;

}  // namespace mola
