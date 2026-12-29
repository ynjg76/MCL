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
static const char* source = "config.hpp"; // where the current gains came from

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
constexpr float WEAVE_COST = 0.3; // seconds per degree
constexpr int COAST_MS = 250; // keep watching after the motion ends to catch drift
constexpr int PAUSE_MS = 150;
constexpr int TEST_PAUSE_MS = 700; // long enough to read each result

static bool shouldAbort(const lemlib::Pose& origin) {
    return !robot::isEnabled() || chassis.getPose().distance(origin) > config::tuner::MAX_WANDER;
}

struct MotionResult {
        float settleTime; // seconds until it stayed within tolerance
        float overshoot; // furthest past the target
        float error; // distance left at the end
};

// Watches a motion that has just been started. remaining() is the signed distance left,
// positive before the target. Returns nullopt if stopped.
template <typename Remaining>
static std::optional<MotionResult> watchMotion(float tolerance, const lemlib::Pose& origin, Remaining remaining) {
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
        if (std::fabs(error) > tolerance) lastOutside = now;
        if (finished == 0 && !chassis.isInMotion()) finished = now;
        pros::delay(10);
    }
    return MotionResult {(lastOutside - start) / 1000.0f, overshoot, std::fabs(error)};
}

template <typename Remaining>
static std::optional<float> scoreMotion(const Scoring& scoring, const lemlib::Pose& origin, Remaining remaining) {
    const std::optional<MotionResult> result = watchMotion(scoring.tolerance, origin, remaining);
    if (!result) return std::nullopt;
    // Grows from the tolerance to twice the tolerance. A sudden step would let chance pick the winner.
    const float unsettled = std::clamp(result->error / scoring.tolerance - 1, 0.0f, 1.0f) * NEVER_SETTLED_COST;
    return result->settleTime + result->overshoot * scoring.overshootCost + result->error * scoring.errorCost +
           unsettled;
}

// Degrees left to turn, the short way around. LemLib turns the short way too, so after a bad
// overshoot the robot can end up facing the right way with a heading that is 360 off.
static float turnLeft(float target) { return std::remainder(target - chassis.getPose().theta, 360.0f); }

static void showProgress(const char* axis, int run, const Gains& gains, float cost) {
    dashboard.setMessage(0, "Tuning %s   test %d/%d", axis, run, config::tuner::MAX_EVALUATIONS);
    dashboard.setMessage(1, "kP %.2f kI %.2f kD %.1f cost %.2f", gains.kP, gains.kI, gains.kD, cost);
    std::printf("%s,%d,%.3f,%.3f,%.3f,%.3f\n", axis, run, gains.kP, gains.kI, gains.kD, cost);
}

// Drives straight ahead and back, and returns how many degrees the heading swung from side to side.
// A turn ends as soon as it is close, so it cannot show gains that never stop correcting.
static std::optional<float> measureWeave(const lemlib::Pose& origin) {
    constexpr float DISTANCE = 48;
    constexpr float UNSTEERED = 7.5; // LemLib stops steering this close to the target
    constexpr float NOISE = 0.2; // degrees, smaller changes are not counted
    const float heading = origin.theta * static_cast<float>(M_PI) / 180;
    float weave = 0;
    for (const float target : {DISTANCE, 0.0f}) {
        const float first = chassis.getPose().theta;
        float last = first;
        float turned = 0;
        chassis.moveToPoint(origin.x + std::sin(heading) * target, origin.y + std::cos(heading) * target, 2500,
                            {.forwards = target > 0});
        while (chassis.isInMotion()) {
            if (shouldAbort(origin)) return std::nullopt;
            const lemlib::Pose pose = chassis.getPose();
            const float left = std::fabs(target - pose.distance(origin));
            const float now = pose.theta;
            if (left > UNSTEERED && std::fabs(now - last) > NOISE) {
                turned += std::fabs(now - last);
                last = now;
            }
            pros::delay(10);
        }
        weave += turned - std::fabs(last - first);
        pros::delay(PAUSE_MS);
    }
    return weave;
}

static std::optional<float> testAngular(const Gains& gains, const lemlib::Pose& origin) {
    robot::setGains(chassis.angularPID, gains);
    // Returns to the start each time while covering turns of 90, 45, 125 and 170 degrees.
    constexpr std::array<float, 4> TARGETS {90, 45, 170, 0};
    float total = 0;
    for (const float offset : TARGETS) {
        const float target = origin.theta + offset;
        const float sign = turnLeft(target) > 0 ? 1 : -1;
        chassis.turnToHeading(target, 2500);
        const auto cost =
            scoreMotion(ANGULAR_SCORING, origin, [&] { return sign * turnLeft(target); });
        if (!cost) return std::nullopt;
        total += *cost;
        pros::delay(PAUSE_MS);
    }
    const std::optional<float> weave = measureWeave(origin);
    if (!weave) return std::nullopt;
    return total + *weave * WEAVE_COST;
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

static void tune(const char* axis, lemlib::PID& pid, Gains& stored, const std::vector<Gains>& guesses,
                 const Bounds& bounds,
                 std::optional<float> (*test)(const Gains&, const lemlib::Pose&)) {
    dashboard.setMessage(0, "Tuning %s", axis);
    if (pros::battery::get_capacity() < 50) dashboard.setMessage(1, "Battery under 50%%: results will be off");
    const lemlib::Pose origin = chassis.getPose();
    int run = 0;
    const std::optional<Gains> result =
        searchGains(stored, guesses, bounds, config::tuner::MAX_EVALUATIONS, [&](const Gains& gains) {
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
    source = saved ? "SD card" : "last tune";
    dashboard.setMessage(0, "%s: kP %.3f kI %.3f kD %.3f", axis, stored.kP, stored.kI, stored.kD);
    dashboard.setMessage(1, "%s", saved ? "Saved to SD card" : "NO SD CARD: copy these into config.hpp");
    robot::controller.rumble(saved ? "." : "---");
}

bool applySavedGains() {
    const std::optional<StoredGains> saved = loadGains(config::GAINS_FILE);
    if (!saved) return false;
    current = *saved;
    source = "SD card";
    robot::setGains(chassis.lateralPID, current.lateral);
    robot::setGains(chassis.angularPID, current.angular);
    return true;
}

// Starting points from gentle to stiff.
static const std::vector<Gains> ANGULAR_GUESSES {{4, 0, 28}, {5, 0, 45}, {7, 0, 45}, {8, 0, 64}};
static const std::vector<Gains> LATERAL_GUESSES {{6, 0, 35}, {10, 0, 80}, {17, 0, 170}, {30, 0, 290}};

void tuneAngular() {
    tune("angular", chassis.angularPID, current.angular, ANGULAR_GUESSES, {0.5, 12, 1, 120}, testAngular);
}

void tuneLateral() {
    tune("lateral", chassis.lateralPID, current.lateral, LATERAL_GUESSES, {2, 40, 2, 300}, testLateral);
}

// ------------------------------------------------------------------ PID test
// The worst of a group of moves, and whether that is good enough.
struct Summary {
        float maxOvershoot, maxError; // limits for "good"
        MotionResult worst {};
        float totalTime = 0;
        int count = 0;

        void add(const MotionResult& result) {
            worst.overshoot = std::max(worst.overshoot, result.overshoot);
            worst.error = std::max(worst.error, result.error);
            totalTime += result.settleTime;
            count++;
        }
        void show(std::size_t line, const char* name, const char* unit) const {
            const bool isGood = worst.overshoot <= maxOvershoot && worst.error <= maxError;
            dashboard.setMessage(line, "%-6s %s off %.1f over %.1f %s, %.2f s", name, isGood ? "good" : "RETUNE",
                                 worst.error, worst.overshoot, unit, totalTime / count);
        }
};

// Shows one finished move. Returns false if the program was stopped.
static bool record(Summary& summary, const char* move, const std::optional<MotionResult>& result) {
    if (!result) return false;
    summary.add(*result);
    dashboard.setMessage(0, "%s: off %.2f  over %.2f  %.2f s", move, result->error, result->overshoot,
                         result->settleTime);
    std::printf("%s,%.2f,%.2f,%.2f\n", move, result->error, result->overshoot, result->settleTime);
    pros::delay(TEST_PAUSE_MS);
    return true;
}

static bool runMoves(const lemlib::Pose& origin, Summary& turns, Summary& drives) {
    const auto turn = [&](const char* move, float target) {
        const float sign = turnLeft(target) > 0 ? 1 : -1;
        chassis.turnToHeading(target, 2500);
        return record(turns, move, watchMotion(ANGULAR_SCORING.tolerance, origin, [&] {
                          return sign * turnLeft(target);
                      }));
    };
    const auto straight = [&](const char* move, float target) {
        const bool forwards = target > chassis.getPose().y;
        chassis.moveToPoint(0, target, 3000, {.forwards = forwards});
        return record(drives, move, watchMotion(LATERAL_SCORING.tolerance, origin, [&] {
                          return (forwards ? 1 : -1) * (target - chassis.getPose().y);
                      }));
    };
    // Turns while it drives, so this one needs both sets of gains. It has no "past the target".
    const auto diagonal = [&](const char* move, const lemlib::Pose& target, bool forwards) {
        chassis.moveToPoint(target.x, target.y, 3000, {.forwards = forwards});
        return record(drives, move, watchMotion(LATERAL_SCORING.tolerance, origin, [&] {
                          return chassis.getPose().distance(target);
                      }));
    };

    if (!turn("Right 30", 30) || !turn("Left 90", -60) || !turn("Right 170", 110) || !turn("Left 110", 0)) return false;
    return straight("Forward 12", 12) && straight("Forward 36", 48) && straight("Back 24", 24) &&
           straight("Back 24", 0) && diagonal("Diagonal", {24, 24}, true) && diagonal("Diagonal back", {0, 0}, false) &&
           turn("Straighten", 0);
}

void testPid() {
    dashboard.setMessage(1, "Gains from %s", source);
    Summary turns {.maxOvershoot = 6, .maxError = 2};
    Summary drives {.maxOvershoot = 2, .maxError = 1};
    if (!runMoves(chassis.getPose(), turns, drives)) {
        dashboard.setMessage(0, "Stopped before the end.");
        return;
    }
    turns.show(0, "Turns", "deg");
    drives.show(1, "Drives", "in");
}

} // namespace tuner
