#include "mcl/localizer.hpp"
#include <cmath>
#include <limits>
#include "pros/distance.hpp"
#include "pros/error.h"
#include "robot/devices.hpp"

namespace mcl {

namespace cfg = config::mcl;
constexpr float MM_PER_INCH = 25.4;
constexpr float DT = cfg::PERIOD_MS / 1000.0f;

Localizer localizer;

float readInches(std::size_t index) {
    constexpr float NOTHING = std::numeric_limits<float>::quiet_NaN();
    static std::array<pros::Distance, SENSOR_COUNT> sensors = [] {
        return []<std::size_t... I>(std::index_sequence<I...>) {
            return std::array<pros::Distance, SENSOR_COUNT> {pros::Distance(config::DISTANCE_SENSORS[I].port)...};
        }(std::make_index_sequence<SENSOR_COUNT> {});
    }();
    const std::int32_t mm = sensors[index].get_distance();
    if (mm == PROS_ERR || mm <= 0 || mm > 2000) return NOTHING; // 9999 = no object in range
    // Below 200 mm the sensor always reports a confidence of 10, so it says nothing there.
    if (mm > 200 && sensors[index].get_confidence() < cfg::MIN_CONFIDENCE) return NOTHING;
    const float inches = mm / MM_PER_INCH * config::DISTANCE_SENSORS[index].scale + config::DISTANCE_SENSORS[index].bias;
    // No upper limit here: dropping only the readings that came out long would bias the average short.
    return inches < cfg::MIN_READING ? NOTHING : inches;
}

// Shifts LemLib's position without disturbing its heading.
// setPose() also overwrites heading, so if the odometry task ran between our read and write we
// would erase a slice of the turn. Running at top priority for these lines rules that out.
static void nudgeOdometry(Vec2 step) {
    pros::Task self = pros::Task::current();
    const std::uint32_t priority = self.get_priority();
    self.set_priority(TASK_PRIORITY_MAX);
    const lemlib::Pose pose = robot::chassis.getPose(true);
    robot::chassis.setPose(pose.x + step.x, pose.y + step.y, pose.theta, true);
    self.set_priority(priority);
}

void Localizer::start(bool applyCorrections) {
    corrections = applyCorrections;
    restart = true;
    active = true;
    if (taskCreated) return;
    taskCreated = true;
    // Slightly below LemLib's priority so the filter can never delay odometry or motion control.
    pros::Task task([this] { run(); }, TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT, "MCL");
}

void Localizer::stop() { active = false; }

void Localizer::run() {
    std::uint32_t wake = pros::millis();
    while (true) {
        if (active) {
            if (restart.exchange(false)) restartFromOdometry();
            step();
        }
        pros::Task::delay_until(&wake, cfg::PERIOD_MS);
    }
}

void Localizer::restartFromOdometry() {
    const lemlib::Pose pose = robot::chassis.getPose(true);
    lastPosition = {pose.x, pose.y};
    lastTheta = pose.theta;
    filter.reset(lastPosition, cfg::START_SIGMA);
}

void Localizer::step() {
    const lemlib::Pose pose = robot::chassis.getPose(true);
    const Vec2 delta {pose.x - lastPosition.x, pose.y - lastPosition.y};
    const float moved = std::hypot(delta.x, delta.y);
    if (!std::isfinite(moved) || !std::isfinite(pose.theta)) return;
    if (moved > cfg::JUMP_RESET) {
        restartFromOdometry(); // the auton called setPose, so trust it
        return;
    }

    filter.predict(delta);

    const float turnRate = std::fabs(pose.theta - lastTheta) / DT * 180 / static_cast<float>(M_PI);
    if (turnRate < cfg::MAX_TURN_RATE_DEG_S) {
        for (std::size_t i = 0; i < SENSOR_COUNT; i++) status.readings[i] = readInches(i);
        const float lagFraction = cfg::SENSOR_LATENCY_S / DT;
        filter.update(status.readings, pose.theta, {delta.x * lagFraction, delta.y * lagFraction});
        status.reports = filter.getReports();
    }
    status.estimate = filter.getEstimate();
    status.spread = filter.getSpread();

    lastPosition = {pose.x, pose.y};
    lastTheta = pose.theta;
    if (!corrections || !active) return;
    const Vec2 step = correctionStep(status.estimate, status.spread, lastPosition);
    nudgeOdometry(step);
    lastPosition = {lastPosition.x + step.x, lastPosition.y + step.y};
}

} // namespace mcl
