#include "match/dashboard.hpp"
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <vector>
#include "match/run_log.hpp"
#include "match/ui.hpp"
#include "mcl/localizer.hpp"
#include "pros/screen.hpp"
#include "robot/devices.hpp"
#include "robot/lift.hpp"

namespace match {

Dashboard dashboard;

constexpr int LEFT_EDGE = 4;
constexpr int FULL_WIDTH = 47; // letters
constexpr int SENSOR_WIDTH = 30;
constexpr int SENSOR_TOP = 60;
constexpr int LINE_HEIGHT = 20;
constexpr int MESSAGE_TOP = 160;
constexpr int MOTOR_LABEL_X = 308;
constexpr int GAINS_X = 298, GAINS_TOP = 200; // right of the buttons

// Prints padded with spaces, so it fully covers whatever was there before.
__attribute__((format(printf, 4, 5))) static void write(int x, int y, int width, const char* format, ...) {
    std::array<char, 64> text {};
    std::va_list arguments;
    va_start(arguments, format);
    const int length = std::vsnprintf(text.data(), text.size(), format, arguments);
    va_end(arguments);
    for (int i = std::max(length, 0); i < width; i++) text[i] = ' ';
    text[width] = '\0';
    pros::screen::print(pros::E_TEXT_MEDIUM, x, y, "%s", text.data());
}

static std::uint32_t heatColor(double celsius) {
    // At 55 C the motor starts cutting its own power, and it cuts more every 5 C after that.
    constexpr double WARM = 45, HOT = 55;
    if (!std::isfinite(celsius)) return color::GRAY; // unplugged
    if (celsius >= HOT) return color::RED;
    return celsius >= WARM ? color::AMBER : color::GREEN;
}

static void drawMotors(int row, const char* label, const std::vector<double>& temperatures) {
    constexpr int BOX_X = 350, BOX_STEP = 32, BOX_WIDTH = 30, BOX_HEIGHT = 22;
    constexpr int ROW_TOP = 80, ROW_STEP = 26;
    if (temperatures.empty()) return;
    const int y = ROW_TOP + row * ROW_STEP;
    write(MOTOR_LABEL_X, y + 2, 4, "%s", label);
    for (std::size_t i = 0; i < temperatures.size(); i++) {
        const int x = BOX_X + static_cast<int>(i) * BOX_STEP;
        const std::uint32_t box = heatColor(temperatures[i]);
        pros::screen::set_pen(box);
        pros::screen::fill_rect(x, y, x + BOX_WIDTH, y + BOX_HEIGHT);
        pros::screen::set_pen(color::WHITE);
        pros::screen::set_eraser(box);
        if (std::isfinite(temperatures[i])) write(x + 5, y + 2, 2, "%2.0f", temperatures[i]);
        else write(x + 5, y + 2, 2, "--");
        pros::screen::set_eraser(color::BLACK);
    }
}

// Four letters or fewer, however big the gain is.
static std::array<char, 8> shorten(float gain) {
    std::array<char, 8> text {};
    const int thousandths = static_cast<int>(std::lround(gain * 1000));
    if (thousandths > 0 && thousandths < 100) std::snprintf(text.data(), text.size(), ".%03d", thousandths);
    else std::snprintf(text.data(), text.size(), "%.*f", gain >= 99.95f ? 0 : gain >= 9.995f ? 1 : 2, gain);
    return text;
}

// kP, kI and kD in use right now, so they change while the tuner is trying new ones.
static void drawGains(int row, const char* label, const lemlib::PID& pid) {
    const config::Gains gains = robot::getGains(pid);
    write(GAINS_X, GAINS_TOP + row * LINE_HEIGHT, 18, "%s %4s %4s %4s", label, shorten(gains.kP).data(),
          shorten(gains.kI).data(), shorten(gains.kD).data());
}

static void drawSensor(std::size_t i) {
    const int y = SENSOR_TOP + LINE_HEIGHT * static_cast<int>(i + 1);
    const char* name = config::DISTANCE_SENSORS[i].name;
    const bool isRunning = mcl::localizer.isRunning();
    const mcl::Status status = mcl::localizer.getStatus();
    const float reading = isRunning ? status.readings[i] : mcl::readInches(i);
    std::array<char, 8> seen {"--"};
    if (std::isfinite(reading)) std::snprintf(seen.data(), seen.size(), "%.1f", reading);
    if (isRunning)
        write(LEFT_EDGE, y, SENSOR_WIDTH, "%-5s%6s%7.1f %s", name, seen.data(), status.reports[i].expected,
              mcl::toString(status.reports[i].verdict));
    else write(LEFT_EDGE, y, SENSOR_WIDTH, "%-5s%6s", name, seen.data());
}

static void drawMcl() {
    if (!mcl::localizer.isRunning()) {
        const int saved = runLog.getSavedNumber();
        if (saved == RunLog::FAILED) write(LEFT_EDGE, 40, FULL_WIDTH, "MCL  off    run not saved: check SD card");
        else if (saved == RunLog::NOT_SAVED_YET) write(LEFT_EDGE, 40, FULL_WIDTH, "MCL  off");
        else write(LEFT_EDGE, 40, FULL_WIDTH, "MCL  off    saved run%03d.csv", saved);
        return;
    }
    const mcl::Status status = mcl::localizer.getStatus();
    write(LEFT_EDGE, 40, FULL_WIDTH, "MCL  x %7.2f  y %7.2f  +/- %.2f %.2f", status.estimate.x, status.estimate.y,
          status.spread.x, status.spread.y);
}

static void drawLift() {
    const char* claw = !config::claw::ENABLED ? "" : robot::claw.isClosed() ? "shut" : "open";
    if (!robot::lift.isSensorOk()) write(MOTOR_LABEL_X, SENSOR_TOP, 16, "lift no sensor");
    else if (!robot::lift.isZeroed()) write(MOTOR_LABEL_X, SENSOR_TOP, 16, "lift not zeroed");
    else write(MOTOR_LABEL_X, SENSOR_TOP, 16, "lift%5.0f %s", robot::lift.getAngle(), claw);
}

void Dashboard::open(const char* newTitle) {
    title = newTitle;
    part = 0;
    pros::screen::set_eraser(color::BLACK);
    pros::screen::erase();
    pros::screen::set_pen(color::WHITE);
    write(LEFT_EDGE, SENSOR_TOP, SENSOR_WIDTH, "%-5s%6s%7s %s", "inch", "sees", "expect", "MCL says");
    if (!config::lift::ENABLED) write(MOTOR_LABEL_X, SENSOR_TOP, 16, "motor heat (C)");
}

void Dashboard::update(const char* state, float seconds) {
    constexpr int PARTS = 10; // one per loop, so everything refreshes 10 times a second
    pros::screen::set_pen(color::WHITE);
    switch (part) {
        case 0:
            write(LEFT_EDGE, 0, FULL_WIDTH, "%-14.14s %-11s %5.1fs  bat %3d%%", title, state, seconds,
                  static_cast<int>(pros::battery::get_capacity()));
            break;
        case 1: {
            const lemlib::Pose pose = robot::chassis.getPose();
            write(LEFT_EDGE, 20, FULL_WIDTH, "odom x %7.2f  y %7.2f  heading %8.2f", pose.x, pose.y, pose.theta);
            break;
        }
        case 2: drawMcl(); break;
        case 3:
        case 4:
        case 5:
        case 6: drawSensor(part - 3); break;
        case 7:
            for (std::size_t i = 0; i < messages.size(); i++)
                write(LEFT_EDGE, MESSAGE_TOP + LINE_HEIGHT * static_cast<int>(i), FULL_WIDTH, "%s", messages[i].data());
            break;
        case 8:
            drawMotors(0, "L", robot::leftDrive.get_temperature_all());
            drawMotors(1, "R", robot::rightDrive.get_temperature_all());
            break;
        default:
            drawMotors(2, "Lift", robot::lift.getTemperatures());
            if (config::lift::ENABLED) drawLift();
            drawGains(0, "ang", robot::chassis.angularPID);
            drawGains(1, "lat", robot::chassis.lateralPID);
            break;
    }
    part = (part + 1) % PARTS;
}

void Dashboard::setMessage(std::size_t line, const char* format, ...) {
    if (line >= messages.size()) return;
    std::va_list arguments;
    va_start(arguments, format);
    std::vsnprintf(messages[line].data(), MESSAGE_SIZE, format, arguments);
    va_end(arguments);
}

void Dashboard::clearMessages() {
    for (auto& message : messages) message.fill('\0');
}

int hottestMotor() {
    double hottest = 0;
    for (const auto& group : {robot::leftDrive.get_temperature_all(), robot::rightDrive.get_temperature_all(),
                              robot::lift.getTemperatures()})
        for (const double celsius : group)
            if (std::isfinite(celsius)) hottest = std::max(hottest, celsius);
    return static_cast<int>(hottest);
}

} // namespace match
