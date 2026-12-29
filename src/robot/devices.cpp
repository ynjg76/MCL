#include "robot/devices.hpp"
#include <memory>
#include "robot/lift.hpp"

namespace robot {

template <std::size_t N> static std::vector<std::int8_t> toVector(const std::array<std::int8_t, N>& ports) {
    return {ports.begin(), ports.end()};
}

pros::Controller controller(pros::E_CONTROLLER_MASTER);
GatedMotorGroup leftDrive(toVector(config::LEFT_DRIVE_PORTS), pros::MotorGears::blue);
GatedMotorGroup rightDrive(toVector(config::RIGHT_DRIVE_PORTS), pros::MotorGears::blue);

static ScaledImu imu(config::IMU_PORT, config::IMU_SCALE, config::SECOND_IMU_PORT, config::SECOND_IMU_SCALE);
static SafeRotation verticalRotation(config::VERTICAL_ROTATION_PORT);
static SafeRotation horizontalRotation(config::HORIZONTAL_ROTATION_PORT);
static lemlib::TrackingWheel verticalWheel(&verticalRotation, config::VERTICAL_WHEEL_DIAMETER,
                                           config::VERTICAL_WHEEL_OFFSET);
// LemLib's horizontal axis is positive to the LEFT, so the ratio of -1 lets
// "pushed right" be the positive direction in config.hpp like everything else.
static lemlib::TrackingWheel horizontalWheel(&horizontalRotation, config::HORIZONTAL_WHEEL_DIAMETER,
                                             config::HORIZONTAL_WHEEL_OFFSET, -1);

static lemlib::Drivetrain drivetrain(&leftDrive, &rightDrive, config::TRACK_WIDTH, config::DRIVE_WHEEL_DIAMETER,
                                     config::DRIVE_RPM, config::HORIZONTAL_DRIFT);

// kP, kI, kD, anti-windup, small error, small timeout, large error, large timeout, slew
static lemlib::ControllerSettings lateralSettings(config::LATERAL_GAINS.kP, config::LATERAL_GAINS.kI,
                                                  config::LATERAL_GAINS.kD, 3, 0.5, 100, 2, 400, 20);
static lemlib::ControllerSettings angularSettings(config::ANGULAR_GAINS.kP, config::ANGULAR_GAINS.kI,
                                                  config::ANGULAR_GAINS.kD, 3, 1, 100, 3, 400, 0);

static lemlib::OdomSensors sensors(&verticalWheel, nullptr, &horizontalWheel, nullptr, &imu);

// deadband, minimum output, curve gain
static lemlib::ExpoDriveCurve throttleCurve(3, 10, 1.019);
static lemlib::ExpoDriveCurve steerCurve(3, 10, 1.019);

lemlib::Chassis chassis(drivetrain, lateralSettings, angularSettings, sensors, &throttleCurve, &steerCurve);

void initializeDrive() {
    leftDrive.set_gearing(pros::MotorGears::green, config::HALF_WATT_MOTOR_INDEX);
    rightDrive.set_gearing(pros::MotorGears::green, config::HALF_WATT_MOTOR_INDEX);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    chassis.calibrate();
}

void setGains(lemlib::PID& pid, const config::Gains& gains) {
    // LemLib's gains are const, so the PID has to be rebuilt in place.
    // The last two arguments match what lemlib::Chassis passes: anti-windup range and sign-flip reset.
    constexpr float WINDUP_RANGE = 3;
    std::destroy_at(&pid);
    std::construct_at(&pid, gains.kP, gains.kI, gains.kD, WINDUP_RANGE, true);
}

config::Gains getGains(const lemlib::PID& pid) {
    struct Reader : lemlib::PID { // LemLib's gains are protected
            static config::Gains read(const lemlib::PID& pid) {
                return {pid.*(&Reader::kP), pid.*(&Reader::kI), pid.*(&Reader::kD)};
            }
    };
    return Reader::read(pid);
}

void driveArcade() {
    chassis.arcade(controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
                   controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));
}

void stopEverything() {
    setEnabled(false);
    chassis.cancelAllMotions();
    leftDrive.brake();
    rightDrive.brake();
    lift.hold();
}

} // namespace robot
