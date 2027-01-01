#include "match/match_control.hpp"
#include <cstdio>
#include "match/dashboard.hpp"
#include "match/run_log.hpp"
#include "mcl/localizer.hpp"
#include "robot/devices.hpp"
#include "robot/lift.hpp"

namespace match {

using robot::controller;

MatchControl matchControl;

constexpr std::uint32_t COUNTDOWN_MS = 3000;
constexpr std::uint32_t LEAVE_TIMEOUT_MS = 4000;

// x, y, width, height. The dashboard shows the PID gains to the right of these.
constexpr Button START {6, 200, 141, 38, "START", color::GREEN};
constexpr Button DRIVE {153, 200, 141, 38, "DRIVE", color::AMBER};
constexpr Button CANCEL {6, 200, 288, 38, "CANCEL", color::RED};
constexpr Button STOP {6, 200, 288, 38, "STOP", color::RED};
constexpr Button MENU {6, 200, 141, 38, "MENU", color::BLUE};
// Leaving driver control takes a tap in two different places, so a bump cannot do it.
constexpr Button KEEP_DRIVING {6, 200, 141, 38, "KEEP DRIVING", color::GREEN};
constexpr Button LEAVE {153, 200, 141, 38, "LEAVE", color::RED};

static bool pressed(pros::controller_digital_e_t button) { return controller.get_digital_new_press(button); }

void MatchControl::enter(Phase next) {
    phase = next;
    drawn = false;
    // forget presses made in the last phase so they cannot trigger something in this one
    for (const auto button : {pros::E_CONTROLLER_DIGITAL_A, pros::E_CONTROLLER_DIGITAL_B, pros::E_CONTROLLER_DIGITAL_X})
        pressed(button);
    touch.clear();
}

std::vector<Button> MatchControl::getButtons() const {
    switch (phase) {
        case Phase::SELECT: return {START, DRIVE};
        case Phase::COUNTDOWN: return {CANCEL};
        case Phase::RUNNING: return {STOP};
        case Phase::LOCKED: return {MENU, DRIVE};
        case Phase::DRIVER: break;
    }
    if (!canLeaveDriver()) return {};
    if (isAskingToLeave) return {KEEP_DRIVING, LEAVE};
    return {MENU};
}

void MatchControl::draw() {
    if (drawn) return;
    drawn = true;
    if (phase == Phase::SELECT) selector.draw();
    else dashboard.open(phase == Phase::DRIVER ? "Driver" : selector.getSelected().name);
    for (const Button& button : getButtons()) button.draw();
}

void MatchControl::prepareRoutine(const Routine& routine) {
    mcl::localizer.stop();
    robot::chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    robot::chassis.setPose(routine.start);
    if (routine.useMcl) mcl::localizer.start();
    runLog.start(routine.name);
    robot::setEnabled(true);
}

void MatchControl::startRoutine() {
    startTime = pros::millis();
    const Routine& routine = selector.getSelected();
    prepareRoutine(routine);
    dashboard.clearMessages();
    routineDone = false;
    routineTask.emplace(
        [this, &routine] {
            routine.run();
            routineDone = true;
        },
        TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "Routine");
    enter(Phase::RUNNING);
}

void MatchControl::updateCountdown() {
    const std::uint32_t elapsed = pros::millis() - startTime;
    if (pressed(pros::E_CONTROLLER_DIGITAL_A) || touch.tapped(CANCEL)) {
        enter(Phase::SELECT);
        return;
    }
    if (elapsed >= COUNTDOWN_MS) {
        startRoutine();
        return;
    }
    std::array<char, 24> state {};
    std::snprintf(state.data(), state.size(), "STARTS IN %d", static_cast<int>((COUNTDOWN_MS - elapsed) / 1000) + 1);
    dashboard.update(state.data(), 0);
}

void MatchControl::updateRunning() {
    dashboard.update("RUNNING", getSeconds());
    const int limit = selector.getSelected().timeLimitMs;
    const bool outOfTime = limit > 0 && pros::millis() - startTime >= static_cast<std::uint32_t>(limit);
    if (!outOfTime && !routineDone && !pressed(pros::E_CONTROLLER_DIGITAL_A) && !touch.tapped(STOP)) return;
    ranFor = getSeconds();
    robot::stopEverything();
    runLog.stop();
    mcl::localizer.stop();
    enter(Phase::LOCKED);
}

void MatchControl::updateLocked() {
    // Repeat every loop: the routine may still be working through its remaining lines, and each
    // new motion has to be cancelled. This lets it finish by itself, which is safer than deleting
    // the task while it might be holding one of LemLib's or PROS's locks.
    robot::stopEverything();
    dashboard.update("STOPPED", ranFor);
    if (pressed(pros::E_CONTROLLER_DIGITAL_X) || touch.tapped(DRIVE)) {
        // Last resort for a routine sitting in a long delay. The driver never waits for it.
        // It may have been holding a lock, so no other program can be trusted to run after this.
        if (!routineDone) {
            routineTask->remove();
            mustRestart = true;
        }
        enterDriver();
    } else if (routineDone && (pressed(pros::E_CONTROLLER_DIGITAL_B) || touch.tapped(MENU))) {
        enter(Phase::SELECT);
    }
}

void MatchControl::enterDriver() {
    runLog.stop(); // still going if a competition switch ended the program
    mcl::localizer.stop();
    robot::chassis.cancelAllMotions();
    robot::chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    robot::setEnabled(true);
    dashboard.clearMessages();
    if (mustRestart) dashboard.setMessage(0, "Restart the program to get back to the menu");
    startTime = pros::millis();
    isAskingToLeave = false;
    enter(Phase::DRIVER);
}

// With a competition switch plugged in, the switch decides what runs.
bool MatchControl::canLeaveDriver() const { return !mustRestart && !pros::competition::is_connected(); }

void MatchControl::askToLeave(bool ask) {
    isAskingToLeave = ask;
    askTime = pros::millis();
    drawn = false;
    touch.clear();
}

void MatchControl::updateDriver() {
    robot::driveArcade();
    robot::driveMechanisms();
    dashboard.update("DRIVING", getSeconds());
    if (!canLeaveDriver()) return;
    if (!isAskingToLeave) {
        if (touch.tapped(MENU)) askToLeave(true);
    } else if (touch.tapped(LEAVE)) {
        robot::stopEverything();
        enter(Phase::SELECT);
    } else if (touch.tapped(KEEP_DRIVING) || pros::millis() - askTime >= LEAVE_TIMEOUT_MS) {
        askToLeave(false);
    }
}

void MatchControl::updateMenu() {
    draw();
    selector.update(touch);
    text.set(0, selector.getSelected().name);
}

void MatchControl::updateSelection() {
    touch.update();
    updateMenu();
    text.update();
}

void MatchControl::runSelectedNow() {
    const Routine& routine = selector.getSelected();
    prepareRoutine(routine);
    routine.run();
}

void MatchControl::run() {
    if (pros::competition::is_connected()) enterDriver();
    else {
        robot::stopEverything();
        enter(Phase::SELECT);
    }
    while (true) {
        touch.update();
        draw();
        switch (phase) {
            case Phase::SELECT:
                text.set(1, "A:auto X:drive");
                updateMenu();
                if (pressed(pros::E_CONTROLLER_DIGITAL_A)) startRoutine();
                else if (pressed(pros::E_CONTROLLER_DIGITAL_X) || touch.tapped(DRIVE)) enterDriver();
                else if (touch.tapped(START)) {
                    startTime = pros::millis();
                    enter(Phase::COUNTDOWN);
                }
                break;
            case Phase::COUNTDOWN:
                text.set(1, "STARTING A:stop");
                updateCountdown();
                break;
            case Phase::RUNNING:
                text.set(1, "RUNNING A:stop");
                updateRunning();
                break;
            case Phase::LOCKED:
                text.set(1, "X:drive B:menu");
                updateLocked();
                break;
            case Phase::DRIVER:
                text.set(1, "DRIVER");
                updateDriver();
                break;
        }
        text.update();
        pros::delay(10);
    }
}

} // namespace match
