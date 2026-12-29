#pragma once
#include <functional>
#include <optional>
#include <vector>
#include "config.hpp"

namespace tuner {

struct Bounds {
        float minP, maxP, minD, maxD;
};

// Runs one set of test moves and returns a cost (lower = better), or nullopt to abort.
using Evaluate = std::function<std::optional<float>(const config::Gains&)>;

// Pattern search on kP and kD: scale gains up or down, keep changes that help, and take
// smaller steps once nothing does. Then checks whether some kI helps. Returns nullopt if aborted.
std::optional<config::Gains> searchGains(const config::Gains& start, const std::vector<config::Gains>& guesses,
                                         const Bounds& bounds, int maxEvaluations, const Evaluate& evaluate);

struct StoredGains {
        config::Gains lateral, angular;
};

bool saveGains(const char* path, const StoredGains& gains);

// nullopt if the file is missing or any value is unreasonable.
std::optional<StoredGains> loadGains(const char* path);

} // namespace tuner
