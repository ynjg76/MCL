#include "tuner/gain_search.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <vector>

namespace tuner {

using config::Gains;

static bool isSame(const Gains& a, const Gains& b) { return a.kP == b.kP && a.kI == b.kI && a.kD == b.kD; }

std::optional<Gains> searchGains(const Gains& start, const Bounds& bounds, int maxEvaluations,
                                 const Evaluate& evaluate) {
    constexpr float FIRST_FACTOR = 2;
    constexpr float LAST_FACTOR = 1.15;
    constexpr float REQUIRED_IMPROVEMENT = 0.97; // ignore differences that are probably noise
    constexpr int CONFIRMATION_RUNS = 2;
    constexpr int INTEGRAL_RUNS = 4;

    std::vector<Gains> tried {start};
    const std::optional<float> startCost = evaluate(start);
    if (!startCost) return std::nullopt;
    Gains best = start;
    float bestCost = *startCost;

    enum class Outcome { BETTER, NOT_BETTER, ABORTED };
    const auto attempt = [&](const Gains& candidate) {
        const auto matches = [&](const Gains& g) { return isSame(g, candidate); };
        if (std::any_of(tried.begin(), tried.end(), matches)) return Outcome::NOT_BETTER;
        tried.push_back(candidate);
        const std::optional<float> cost = evaluate(candidate);
        if (!cost) return Outcome::ABORTED;
        if (*cost >= bestCost * REQUIRED_IMPROVEMENT) return Outcome::NOT_BETTER;
        best = candidate;
        bestCost = *cost;
        return Outcome::BETTER;
    };
    const auto budgetLeft = [&](int reserved) { return static_cast<int>(tried.size()) < maxEvaluations - reserved; };

    // kD / kP sets how early the robot starts braking, so that ratio is explored first. Then
    // stiffness: kP and kD together. Then kP alone.
    constexpr std::array<std::array<int, 2>, 6> MOVES {{{0, 1}, {0, -1}, {1, 1}, {-1, -1}, {1, 0}, {-1, 0}}};
    for (float factor = FIRST_FACTOR; factor > LAST_FACTOR && budgetLeft(CONFIRMATION_RUNS + INTEGRAL_RUNS);) {
        bool improved = false;
        for (const auto& [p, d] : MOVES) {
            Outcome outcome = Outcome::BETTER;
            // keep going the same way for as long as it helps
            while (outcome == Outcome::BETTER && budgetLeft(CONFIRMATION_RUNS + INTEGRAL_RUNS)) {
                outcome = attempt(
                    {std::clamp(best.kP * std::pow(factor, static_cast<float>(p)), bounds.minP, bounds.maxP), best.kI,
                     std::clamp(best.kD * std::pow(factor, static_cast<float>(d)), bounds.minD, bounds.maxD)});
                if (outcome == Outcome::ABORTED) return std::nullopt;
                improved = improved || outcome == Outcome::BETTER;
            }
        }
        if (!improved) factor = std::sqrt(factor);
    }

    // kI pushes through friction that leaves the robot stuck just short of the target.
    // It is a fraction of kP because it does the same job, a little at a time.
    for (const float fraction : {0.02f, 0.05f, 0.1f, 0.0f}) {
        if (!budgetLeft(CONFIRMATION_RUNS)) break;
        if (attempt({best.kP, best.kP * fraction, best.kD}) == Outcome::ABORTED) return std::nullopt;
    }

    // A lucky run can win the search, so make the winner beat the starting gains again.
    const std::optional<float> confirmedBest = evaluate(best);
    if (!confirmedBest) return std::nullopt;
    const std::optional<float> confirmedStart = evaluate(start);
    if (!confirmedStart) return std::nullopt;
    return bestCost + *confirmedBest <= *startCost + *confirmedStart ? best : start;
}

static bool isReasonable(const Gains& g) {
    const auto ok = [](float value, float max) { return std::isfinite(value) && value >= 0 && value <= max; };
    return ok(g.kP, 100) && g.kP > 0 && ok(g.kI, 10) && ok(g.kD, 1000);
}

bool saveGains(const char* path, const StoredGains& gains) {
    std::FILE* file = std::fopen(path, "w");
    if (file == nullptr) return false;
    const auto& [lat, ang] = gains;
    const int written = std::fprintf(file, "lateral %.4f %.4f %.4f\nangular %.4f %.4f %.4f\n", lat.kP, lat.kI, lat.kD,
                                     ang.kP, ang.kI, ang.kD);
    return std::fclose(file) == 0 && written > 0;
}

std::optional<StoredGains> loadGains(const char* path) {
    std::FILE* file = std::fopen(path, "r");
    if (file == nullptr) return std::nullopt;
    StoredGains g {};
    const int count = std::fscanf(file, " lateral %f %f %f angular %f %f %f", &g.lateral.kP, &g.lateral.kI,
                                  &g.lateral.kD, &g.angular.kP, &g.angular.kI, &g.angular.kD);
    std::fclose(file);
    if (count != 6 || !isReasonable(g.lateral) || !isReasonable(g.angular)) return std::nullopt;
    return g;
}

} // namespace tuner
