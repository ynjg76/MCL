#include "robot/safe_devices.hpp"
#include "pros/error.h"

namespace robot {

static std::atomic<bool> enabledFlag {false};

void setEnabled(bool enabled) { enabledFlag = enabled; }

bool isEnabled() { return enabledFlag; }

std::int32_t SafeRotation::get_position() const {
    const std::int32_t raw = pros::Rotation::get_position();
    total += tracker.update(raw, raw != PROS_ERR).value_or(0);
    return static_cast<std::int32_t>(std::lround(total));
}

std::int32_t SafeRotation::reset_position() const {
    const std::int32_t result = pros::Rotation::reset_position();
    total = 0;
    tracker.rebase(0);
    return result;
}

ScaledImu::ScaledImu(std::uint8_t port, float scale, std::uint8_t secondPort, float secondScale)
    : pros::Imu(port),
      scale(scale),
      secondScale(secondScale) {
    if (secondPort != 0) second.emplace(secondPort);
}

std::int32_t ScaledImu::reset(bool blocking) const {
    total = 0;
    tracker.rebase(0);
    secondTracker.rebase(0);
    if (second) second->reset(false);
    return pros::Imu::reset(blocking);
}

double ScaledImu::get_rotation() const {
    const double raw = pros::Imu::get_rotation();
    const std::optional<double> a = tracker.update(raw, std::isfinite(raw));
    std::optional<double> b;
    if (second) {
        const double secondRaw = second->get_rotation();
        b = secondTracker.update(secondRaw, std::isfinite(secondRaw));
    }
    if (a && b) total += (*a * scale + *b * secondScale) / 2;
    else if (a) total += *a * scale;
    else if (b) total += *b * secondScale;
    return total;
}

double ScaledImu::get_heading() const {
    const double heading = pros::Imu::get_heading();
    return !std::isfinite(heading) && second ? second->get_heading() : heading;
}

bool ScaledImu::is_calibrating() const {
    return pros::Imu::is_calibrating() || (second && second->is_calibrating());
}

pros::ImuStatus ScaledImu::get_status() const {
    const pros::ImuStatus status = pros::Imu::get_status();
    return status == pros::ImuStatus::error && second ? second->get_status() : status;
}

} // namespace robot
