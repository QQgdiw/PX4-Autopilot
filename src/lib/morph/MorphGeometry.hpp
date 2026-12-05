// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include <px4_platform_common/px4_config.h>
namespace morph
{
// Mechanical angle relative to the fully extended position, in radians.
#if defined(CONFIG_MODULES_MEDIUM_HYBRID)
constexpr float Folded = 0.7853981634f;
constexpr float MaxCommandDegrees = 45.f;
#else
constexpr float Folded = 1.05f;
constexpr float MaxCommandDegrees = 60.f;
#endif
}
