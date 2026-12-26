#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>
#include "pros/imu.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"

namespace robot {

// Master enable for everything that moves. There is no field control in Pinnacle,
// so this is what keeps the robot still before, between and after match periods.
void setEnabled(bool enabled);
bool isEnabled();

// Turns raw sensor values into a running total that survives disconnects.
// LemLib would otherwise feed PROS_ERR straight into the robot's position.
class DeltaTracker {
    public:
        explicit DeltaTracker(double maxStep) : maxStep(maxStep) {}

        // Returns the change since the last good reading, or nullopt if this one is unusable.
        std::optional<double> update(double raw, bool valid) {
            if (!valid) {
                last.reset();
                return std::nullopt;
            }
            const std::optional<double> previous = last;
            last = raw;
            if (!previous || std::fabs(raw - *previous) > maxStep) return std::nullopt;
            return raw - *previous;
        }

        void rebase(double raw) { last = raw; }
    private:
        double maxStep;
        std::optional<double> last;
};

// Motor group that brakes instead of moving while the robot is disabled.
class GatedMotorGroup : public pros::MotorGroup {
    public:
        GatedMotorGroup(const std::vector<std::int8_t>& ports, pros::MotorGears gears)
            : pros::MotorGroup(ports, gears) {}

        std::int32_t move(std::int32_t power) const override {
            return isEnabled() ? pros::MotorGroup::move(power) : pros::MotorGroup::brake();
        }
};

// Rotation sensor that holds its last position if the cable comes loose.
class SafeRotation : public pros::Rotation {
    public:
        explicit SafeRotation(std::int8_t port) : pros::Rotation(port) {}

        std::int32_t get_position() const override;
        std::int32_t reset_position() const override;
    private:
        static constexpr double MAX_STEP = 72000; // two turns between reads, in centidegrees
        mutable DeltaTracker tracker {MAX_STEP};
        mutable double total = 0;
};

// One or two inertial sensors with scale correction. With two, their turning is averaged,
// and either can carry on alone. get_rotation() must only be called by LemLib's odometry
// task: use chassis.getPose().theta everywhere else.
class ScaledImu : public pros::Imu {
    public:
        ScaledImu(std::uint8_t port, float scale, std::uint8_t secondPort, float secondScale);

        std::int32_t reset(bool blocking = false) const override;
        double get_rotation() const override;
        double get_heading() const override;
        bool is_calibrating() const override;
        pros::ImuStatus get_status() const override;
    private:
        static constexpr double MAX_STEP = 90; // degrees between reads
        float scale;
        float secondScale;
        std::optional<pros::Imu> second;
        mutable DeltaTracker tracker {MAX_STEP};
        mutable DeltaTracker secondTracker {MAX_STEP};
        mutable double total = 0;
};

} // namespace robot
