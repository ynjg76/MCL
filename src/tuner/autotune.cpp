#include "tuner/autotune.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include "match/dashboard.hpp"
#include "pros/misc.hpp"
#include "robot/devices.hpp"
#include "tuner/gain_search.hpp"

namespace tuner {

using config::Gains;
using match::dashboard;
using robot::chassis;

static StoredGains current {config::LATERAL_GAINS, config::ANGULAR_GAINS};

// How a finished move is judged. Costs are in seconds: a unit of overshoot or leftover
// error is worth this much extra time.
struct Scoring {
        float tolerance; // inches or degrees
        float overshootCost;
        float errorCost;
};

constexpr Scoring LATERAL_SCORING {0.5, 0.5, 0.6};
constexpr Scoring ANGULAR_SCORING {1.0, 0.05, 0.15};
constexpr float NEVER_SETTLED_COST = 1.0;
constexpr int COAST_MS = 250; // keep watching after the motion ends to catch drift
constexpr int PAUSE_MS = 150;

static bool shouldAbort(const lemlib::Pose& origin) {
    return !robot::isEnabled() || chassis.getPose().distance(origin) > config::tuner::MAX_WANDER;
}

// Watches a motion that has just been started. remaining() is the signed distance left,
// positive before the target. Returns the cost, or nullopt if stopped.
template <typename Remaining>
static std::optional<float> scoreMotion(const Scoring& scoring, const lemlib::Pose& origin, Remaining remaining) {
    const std::uint32_t start = pros::millis();
    std::uint32_t finished = 0;
    std::uint32_t lastOutside = start;
    float overshoot = 0;
    float error = 0;
    while (finished == 0 || pros::millis() - finished < COAST_MS) {
        if (shouldAbort(origin)) return std::nullopt;
        const std::uint32_t now = pros::millis();
        error = remaining();
        overshoot = std::max(overshoot, -error);
        if (std::fabs(error) > scoring.tolerance) lastOutside = now;
        if (finished == 0 && !chassis.isInMotion()) finished = now;
        pros::delay(10);
    }
    const float settleTime = (lastOutside - start) / 1000.0f;
    const float unsettled = std::fabs(error) > scoring.tolerance ? NEVER_SETTLED_COST : 0;
    return settleTime + overshoot * scoring.overshootCost + std::fabs(error) * scoring.errorCost + unsettled;
}

static void showProgress(const char* axis, int run, const Gains& gains, float cost) {
    dashboard.setMessage(0, "Tuning %s   test %d/%d", axis, run, config::tuner::MAX_EVALUATIONS);
    dashboard.setMessage(1, "kP %.2f kI %.2f kD %.1f cost %.2f", gains.kP, gains.kI, gains.kD, cost);
    std::printf("%s,%d,%.3f,%.3f,%.3f,%.3f\n", axis, run, gains.kP, gains.kI, gains.kD, cost);
}

static std::optional<float> testAngular(const Gains& gains, const lemlib::Pose& origin) {
    robot::setGains(chassis.angularPID, gains);
    // Returns to the start each time while covering turns of 90, 45, 125 and 170 degrees.
    constexpr std::array<float, 4> TARGETS {90, 45, 170, 0};
    float total = 0;
    float previous = 0;
    for (const float offset : TARGETS) {
        const float target = origin.theta + offset;
        const float sign = offset > previous ? 1 : -1;
        previous = offset;
        chassis.turnToHeading(target, 2500);
        const auto cost =
            scoreMotion(ANGULAR_SCORING, origin, [&] { return sign * (target - chassis.getPose().theta); });
        if (!cost) return std::nullopt;
        total += *cost;
        pros::delay(PAUSE_MS);
    }
    return total;
}

static std::optional<float> testLateral(const Gains& gains, const lemlib::Pose& origin) {
    robot::setGains(chassis.lateralPID, gains);
    constexpr std::array<float, 4> TARGETS {24, 0, 48, 0};
    const float heading = origin.theta * static_cast<float>(M_PI) / 180;
    const float s = std::sin(heading), c = std::cos(heading);
    float total = 0;
    float previous = 0;
    for (const float target : TARGETS) {
        const bool forwards = target > previous;
        previous = target;
        chassis.moveToPoint(origin.x + s * target, origin.y + c * target, 3000, {.forwards = forwards});
        const auto cost = scoreMotion(LATERAL_SCORING, origin, [&] {
            const lemlib::Pose pose = chassis.getPose();
            const float along = (pose.x - origin.x) * s + (pose.y - origin.y) * c;
            return (forwards ? 1 : -1) * (target - along);
        });
        if (!cost) return std::nullopt;
        total += *cost;
        pros::delay(PAUSE_MS);
    }
    chassis.turnToHeading(origin.theta, 800); // straighten up so errors do not build between tests
    chassis.waitUntilDone();
    return total;
}

static void tune(const char* axis, lemlib::PID& pid, Gains& stored, const Bounds& bounds,
                 std::optional<float> (*test)(const Gains&, const lemlib::Pose&)) {
    dashboard.setMessage(0, "Tuning %s", axis);
    if (pros::battery::get_capacity() < 50) dashboard.setMessage(1, "Battery under 50%%: results will be off");
    const lemlib::Pose origin = chassis.getPose();
    int run = 0;
    const std::optional<Gains> result =
        searchGains(stored, bounds, config::tuner::MAX_EVALUATIONS, [&](const Gains& gains) {
            const std::optional<float> cost = test(gains, origin);
            if (cost) showProgress(axis, ++run, gains, *cost);
            return cost;
        });

    chassis.cancelAllMotions();
    while (chassis.isInMotion()) pros::delay(10);
    if (result) stored = *result;
    robot::setGains(pid, stored);
    if (!result) {
        dashboard.setMessage(0, "Stopped. Kept the old gains.");
        return;
    }
    const bool saved = saveGains(config::GAINS_FILE, current);
    dashboard.setMessage(0, "%s: kP %.3f kI %.3f kD %.3f", axis, stored.kP, stored.kI, stored.kD);
    dashboard.setMessage(1, "%s", saved ? "Saved to SD card" : "NO SD CARD: copy these into config.hpp");
    robot::controller.rumble(saved ? "." : "---");
}

bool applySavedGains() {
    const std::optional<StoredGains> saved = loadGains(config::GAINS_FILE);
    if (!saved) return false;
    current = *saved;
    robot::setGains(chassis.lateralPID, current.lateral);
    robot::setGains(chassis.angularPID, current.angular);
    return true;
}

void tuneAngular() { tune("angular", chassis.angularPID, current.angular, {0.5, 12, 1, 120}, testAngular); }

void tuneLateral() { tune("lateral", chassis.lateralPID, current.lateral, {2, 40, 2, 300}, testLateral); }

} // namespace tuner
