#include "main.h"
#include "match/match_control.hpp"
#include "match/run_log.hpp"
#include "robot/devices.hpp"
#include "robot/lift.hpp"
#include "tuner/autotune.hpp"

void initialize() {
    pros::screen::print(pros::E_TEXT_MEDIUM, 2, "Calibrating: do not touch the robot");
    robot::initializeDrive();
    robot::lift.initialize();
    tuner::applySavedGains();
}

// With no field control attached, PROS goes straight from initialize() to opcontrol(),
// so the whole match runs from here. See match_control.hpp for the button flow.
void opcontrol() { match::matchControl.run(); }

// The remaining functions only run with a competition switch plugged in, for practice.
void autonomous() { match::matchControl.runSelectedNow(); }

void competition_initialize() {
    while (true) {
        match::matchControl.updateSelection();
        pros::delay(20);
    }
}

void disabled() {
    robot::stopEverything();
    match::runLog.stop();
    competition_initialize();
}
