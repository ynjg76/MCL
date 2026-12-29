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

// Built on first use so nothing touches these ports while the lift or claw is off.
static GatedMotorGroup& motors() {
    static GatedMotorGroup group({cfg::PORTS.begin(), cfg::PORTS.end()}, pros::MotorGears::red);
    return group;
}

static SafeRotation& sensor() {
    static SafeRotation rotation(cfg::ROTATION_PORT);
    return rotation;
}

static pros::adi::DigitalOut& piston() {
    static pros::adi::DigitalOut solenoid(config::claw::ADI_PORT,
                                         config::claw::STARTS_CLOSED == config::claw::CLOSED_WHEN_EXTENDED);
    return solenoid;
}

void Lift::initialize() {
    if (config::claw::ENABLED) piston();
    if (!cfg::ENABLED) return;
    motors().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    static pros::Task task([this] {
        while (true) {
            update();
            pros::delay(10);
        }
    });
}

// Slows down near the end it is heading for, and stops just before it. speed is in degrees per second.
static float limitPower(float power, float angle, float speed) {
    constexpr float COAST_S = 0.1; // how long the lift keeps going after the power changes
    constexpr float WRONG_ZERO = -8; // it cannot really be this far below the bottom
    if (power > 0 && angle < WRONG_ZERO) return 0;
    const float ahead = angle + speed * COAST_S;
    const float left = (power > 0 ? cfg::MAX_ANGLE - ahead : ahead - cfg::MIN_ANGLE) - cfg::STOP_MARGIN;
    if (left <= 0) return 0;
    const float slowest = power > 0 ? cfg::SLOW_POWER : cfg::ZERO_POWER; // the rubber bands fight it near the bottom
    const float limit = slowest + (cfg::MAX_POWER - slowest) * std::min(left / cfg::SLOW_ZONE, 1.0f);
    return std::clamp(power, -limit, limit);
}

float Lift::drivePower(int newDirection) {
    if (newDirection != drivenDirection) {
        drivenDirection = newDirection;
        drivenSince = pros::millis();
    }
    const float builtUp = std::min((pros::millis() - drivenSince) / cfg::BUILD_UP_MS, 1.0f);
    const float start = std::min(cfg::START_POWER, cfg::MAX_POWER);
    return newDirection * (start + (cfg::MAX_POWER - start) * builtUp);
}

void Lift::update() {
    static lemlib::PID pid(cfg::GAINS.kP, cfg::GAINS.kI, cfg::GAINS.kD, 10, true);
    sensorOk = sensor().pros::Rotation::get_position() != PROS_ERR;
    const float position = sensor().get_position() / 100.0f;
    const float newAngle = position - zero;
    constexpr float UPDATES_PER_S = 100;
    constexpr float SMOOTHING = 0.3;
    speed += ((newAngle - angle) * UPDATES_PER_S - speed) * SMOOTHING;
    angle = newAngle;
    if (!sensorOk || !isEnabled()) {
        // no feedback means no limits: hold in place rather than drive blind
        motors().brake();
        pid.reset();
        drivenDirection = 0;
        lastMoved = 0;
        return;
    }
    if (!zeroed) {
        findZero(position);
        return;
    }
    const Mode now = mode;
    if (now != Mode::TARGET) pid.reset();
    if (now != Mode::DRIVE) drivenDirection = 0;
    float power = 0;
    if (now == Mode::DRIVE) power = drivePower(direction);
    if (now == Mode::TARGET) power = pid.update(target - angle);
    const int limited = static_cast<int>(limitPower(power, angle, speed));
    if (limited == 0) motors().brake();
    else motors().move(limited);
}

void Lift::findZero(float position) {
    constexpr float MOVED = 0.3; // degrees
    constexpr float WRONG_WAY = 8; // degrees
    constexpr float RAMP = 0.06; // power added per update for each degree per second it is too slow
    constexpr std::uint32_t STILL_MS = 400;
    if (lastMoved == 0) {
        startPosition = position;
        push = 0;
        speed = 0;
    }
    if (position - startPosition > WRONG_WAY) { // a motor or sensor is backward: stop before it over-centers
        motors().brake();
        return;
    }
    push = std::clamp(push + (cfg::ZERO_SPEED + speed) * RAMP, 0.0f, cfg::ZERO_POWER);
    // Only counts as stopped while pushing as hard as it may. Until then it might just need more force.
    if (lastMoved == 0 || push < cfg::ZERO_POWER || std::fabs(position - lastPosition) > MOVED) {
        lastPosition = position;
        lastMoved = pros::millis();
    }
    if (pros::millis() - lastMoved < STILL_MS) {
        motors().move(-static_cast<int>(push));
        return;
    }
    motors().brake();
    zero = position;
    angle = 0;
    speed = 0;
    zeroed = true;
}

void Lift::drive(int newDirection) {
    if (newDirection == 0) {
        if (mode == Mode::DRIVE) mode = Mode::HOLD; // leaves an auton's target alone
        return;
    }
    direction = newDirection;
    mode = Mode::DRIVE;
}

void Lift::moveTo(float degrees) {
    target = std::clamp(degrees, cfg::MIN_ANGLE + cfg::STOP_MARGIN, cfg::MAX_ANGLE - cfg::STOP_MARGIN);
    mode = Mode::TARGET;
}

bool Lift::isSettled() const { return sensorOk && zeroed && std::fabs(target - angle) < cfg::TOLERANCE; }

void Lift::waitUntilSettled(int timeoutMs) const {
    const std::uint32_t start = pros::millis();
    while (isEnabled() && !isSettled() && pros::millis() - start < static_cast<std::uint32_t>(timeoutMs))
        pros::delay(10);
}

void Lift::hold() {
    if (!cfg::ENABLED) return;
    mode = Mode::HOLD;
    motors().brake();
}

std::vector<double> Lift::getTemperatures() const {
    if (!cfg::ENABLED) return {};
    return motors().get_temperature_all();
}

void Claw::set(bool shouldClose) {
    if (!config::claw::ENABLED || !isEnabled()) return;
    piston().set_value(shouldClose == config::claw::CLOSED_WHEN_EXTENDED);
    closed = shouldClose;
}

void driveMechanisms() {
    const bool up = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
    const bool down = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
    lift.drive(up - down);
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) claw.toggle();
}

} // namespace robot
