#pragma once
#include "config.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "pros/misc.hpp"
#include "robot/safe_devices.hpp"

namespace robot {

extern pros::Controller controller;
extern GatedMotorGroup leftDrive;
extern GatedMotorGroup rightDrive;
extern lemlib::Chassis chassis;

// Calibrates sensors. The robot must not move for about 3 seconds.
void initializeDrive();

// Replaces a LemLib PID's gains. Only call while no motion is running.
void setGains(lemlib::PID& pid, const config::Gains& gains);

// The gains a LemLib PID is using right now.
config::Gains getGains(const lemlib::PID& pid);

// One step of split arcade: left stick drives, right stick turns.
void driveArcade();

// Disables every output and cancels LemLib motions. Safe to call repeatedly.
void stopEverything();

} // namespace robot
