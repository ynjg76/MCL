#include "tuner/gain_search.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <vector>

namespace tuner {

using config::Gains;

static bool isSame(const Gains& a, const Gains& b) { return a.kP == b.kP && a.kI == b.kI && a.kD == b.kD; }

// One set of gains and the average cost of every test it has had. No two runs come out the same.
struct Trial {
        Gains gains;
        float total;
        int runs;

        float cost() const { return total / runs; }
};

static bool isCheaper(const Trial& a, const Trial& b) { return a.cost() < b.cost(); }

std::optional<Gains> searchGains(const Gains& start, const std::vector<Gains>& guesses, const Bounds& bounds,
                                 int maxEvaluations, const Evaluate& evaluate) {
    constexpr float FIRST_FACTOR = 1.6;
    constexpr float LAST_FACTOR = 1.1;
    constexpr float FIRST_INTEGRAL = 0.08; // of kP
    constexpr std::size_t FINALISTS = 3;
    constexpr int FINAL_RUNS = 2; // extra tests for each finalist

    std::vector<Trial> trials;
    int used = 0;
    bool aborted = false;
    const auto test = [&](std::size_t i) {
        const std::optional<float> cost = evaluate(trials[i].gains);
        used++;
        if (!cost) aborted = true;
        else trials[i] = {trials[i].gains, trials[i].total + *cost, trials[i].runs + 1};
    };
    const auto add = [&](const Gains& gains) {
        trials.push_back({gains, 0, 0});
        test(trials.size() - 1);
    };
    const auto findBest = [&] {
        return static_cast<std::size_t>(std::min_element(trials.begin(), trials.end(), isCheaper) - trials.begin());
    };
    // A lucky run can look best, so the leader has to stay in front when it is tested again.
    const auto confirmBest = [&] {
        while (!aborted && trials[findBest()].runs < 2) test(findBest());
        return findBest();
    };

    // Look far and wide first. Small steps from a bad start only find the best of the bad gains.
    add(start);
    for (const Gains& guess : guesses) {
        if (aborted) return std::nullopt;
        if (!isSame(guess, start)) add(guess);
    }
    if (aborted) return std::nullopt;
    std::size_t best = confirmBest();

    // Then improve the leader with smaller and smaller steps: kD, kP and kD together, kP, and kI.
    // kI pushes through friction that leaves the robot stuck just short of the target.
    struct Move {
            int p, i, d;
    };
    constexpr std::array<Move, 8> MOVES {
        {{0, 0, 1}, {0, 0, -1}, {1, 1, 1}, {-1, -1, -1}, {0, 1, 0}, {0, -1, 0}, {1, 0, 0}, {-1, 0, 0}}};
    const int searchBudget = maxEvaluations - static_cast<int>(FINALISTS) * FINAL_RUNS;
    for (float factor = FIRST_FACTOR; factor > LAST_FACTOR && used < searchBudget; factor = std::sqrt(factor)) {
        for (const Move& move : MOVES) {
            while (used < searchBudget) { // keep going the same way for as long as it helps
                const Gains from = trials[best].gains;
                const auto scale = [&](float gain, int power) {
                    return gain * std::pow(factor, static_cast<float>(power));
                };
                Gains next {std::clamp(scale(from.kP, move.p), bounds.minP, bounds.maxP), scale(from.kI, move.i),
                            std::clamp(scale(from.kD, move.d), bounds.minD, bounds.maxD)};
                if (move.p == 0 && move.i != 0) // kI matters little by little, so it takes bigger steps
                    next.kI = from.kI > 0  ? scale(from.kI, 2 * move.i)
                              : move.i > 0 ? from.kP * FIRST_INTEGRAL
                                           : 0;
                const auto matches = [&](const Trial& trial) { return isSame(trial.gains, next); };
                if (std::any_of(trials.begin(), trials.end(), matches)) break;
                add(next);
                if (aborted) return std::nullopt;
                const std::size_t leader = confirmBest();
                if (aborted) return std::nullopt;
                if (leader == best) break;
                best = leader;
            }
        }
    }

    // Test the finalists again and keep the one with the best average.
    std::sort(trials.begin(), trials.end(), isCheaper);
    trials.resize(std::min(trials.size(), FINALISTS));
    for (int run = 0; run < FINAL_RUNS; run++)
        for (std::size_t i = 0; i < trials.size(); i++) {
            test(i);
            if (aborted) return std::nullopt;
        }
    return trials[findBest()].gains;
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
