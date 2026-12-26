#include "robot/lift.hpp"
#include <algorithm>
#include <cmath>
#include "lemlib/pid.hpp"
#include "pros/adi.hpp"
#include "pros/error.h"
#include "robot/devices.hpp"

namespace robot {

namespace cfg = config::lift;

Lift lift;
Claw claw;

// Built on first use so nothing touches these ports while MECHANISMS_ENABLED is false.
static GatedMotorGroup& motors() {
    static GatedMotorGroup group({cfg::PORTS.begin(), cfg::PORTS.end()}, pros::MotorGears::red);
    return group;
}

static pros::Rotation& sensor() {
    static pros::Rotation rotation(cfg::ROTATION_PORT);
    return rotation;
}

static pros::adi::DigitalOut& piston() {
    static pros::adi::DigitalOut solenoid(config::claw::ADI_PORT,
                                         config::claw::STARTS_CLOSED == config::claw::CLOSED_WHEN_EXTENDED);
    return solenoid;
}

void Lift::initialize() {
    if (!config::MECHANISMS_ENABLED) return;
    motors().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    sensor().reset_position();
    angle = cfg::BOTTOM_ANGLE;
    target = cfg::BOTTOM_ANGLE;
    piston();
    static pros::Task task([this] {
        while (true) {
            update();
            pros::delay(10);
        }
    });
}

void Lift::update() {
    static lemlib::PID pid(cfg::GAINS.kP, cfg::GAINS.kI, cfg::GAINS.kD, 10, true);
    const std::int32_t raw = sensor().get_position();
    sensorOk = raw != PROS_ERR;
    if (!sensorOk || !isEnabled()) {
        // no feedback means no control: hold in place rather than drive blind
        motors().brake();
        pid.reset();
        return;
    }
    angle = cfg::BOTTOM_ANGLE + raw / 100.0f * cfg::SENSOR_TO_ARM;
    // the load's leverage on the arm shrinks as it moves away from horizontal
    const float gravity = cfg::GRAVITY * std::cos(angle * static_cast<float>(M_PI) / 180);
    const float power = pid.update(target - angle) + gravity;
    motors().move(static_cast<int>(std::clamp(power, -cfg::MAX_POWER, cfg::MAX_POWER)));
}

void Lift::moveTo(float armAngle) { target = std::clamp(armAngle, cfg::MIN_ANGLE, cfg::MAX_ANGLE); }

void Lift::moveToPreset(std::size_t index) {
    preset = std::min(index, cfg::PRESETS.size() - 1);
    moveTo(cfg::PRESETS[preset]);
}

void Lift::stepPreset(int direction) {
    const int last = static_cast<int>(cfg::PRESETS.size()) - 1;
    moveToPreset(std::clamp(static_cast<int>(preset.load()) + direction, 0, last));
}

bool Lift::isSettled() const { return sensorOk && std::fabs(target - angle) < cfg::TOLERANCE; }

void Lift::waitUntilSettled(int timeoutMs) const {
    const std::uint32_t start = pros::millis();
    while (isEnabled() && !isSettled() && pros::millis() - start < static_cast<std::uint32_t>(timeoutMs))
        pros::delay(10);
}

void Lift::hold() {
    if (!config::MECHANISMS_ENABLED) return;
    motors().brake();
    if (sensorOk) target = angle.load(); // do not lurch back to an old target when re-enabled
}

std::vector<double> Lift::getTemperatures() const {
    if (!config::MECHANISMS_ENABLED) return {};
    return motors().get_temperature_all();
}

void Claw::set(bool shouldClose) {
    if (!config::MECHANISMS_ENABLED || !isEnabled()) return;
    piston().set_value(shouldClose == config::claw::CLOSED_WHEN_EXTENDED);
    closed = shouldClose;
}

void driveMechanisms() {
    if (!config::MECHANISMS_ENABLED) return;
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) lift.stepPreset(1);
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) lift.stepPreset(-1);
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) claw.toggle();
}

} // namespace robot
