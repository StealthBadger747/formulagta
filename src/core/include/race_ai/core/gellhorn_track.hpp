#pragma once

#include "race_ai/core/path.hpp"
#include "race_ai/core/track.hpp"
#include "race_ai/core/track_learning.hpp"

namespace race_ai::core {

using GellhornPathOptions = PathBakeOptions;

// Closed Gellhorn centerline fitted from the 15 opponent trajectories in the
// v0.24 race capture. Coordinates use the game's global world-space metres.
[[nodiscard]] Centerline GellhornCenterline();

// Its checkpoints, in the order the game announces them.
[[nodiscard]] std::vector<Vec3> GellhornCheckpoints();

// Bakes the bounded racing line and braking/traction speed profile used by the
// live Mode B guide. The returned path owns its centerline and speed profile.
[[nodiscard]] PlannedPath BakeGellhornPath(
    const GellhornPathOptions& options = {});

}  // namespace race_ai::core
