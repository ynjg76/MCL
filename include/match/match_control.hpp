#pragma once
#include <atomic>
#include <cstdint>
#include <optional>
#include <vector>
#include "match/selector.hpp"
#include "pros/rtos.hpp"

namespace match {

// Runs a match without field control:
//
//   SELECT --A--> RUNNING --A, time limit or finished--> LOCKED --X--> DRIVER
//     |                                                    |
//     +--X (solo driving match)--> DRIVER                  +--B--> SELECT
//
// Every step also has a button on the brain screen. Tapping START counts down first
// (COUNTDOWN), to get your hand clear. Tapping MENU then LEAVE in DRIVER goes back to SELECT.
// Nothing can move in SELECT, COUNTDOWN or LOCKED.
class MatchControl {
    public:
        void run(); // never returns
        void updateSelection(); // for use while a competition switch has the robot disabled
        void runSelectedNow(); // for use when a competition switch starts autonomous
    private:
        enum class Phase { SELECT, COUNTDOWN, RUNNING, LOCKED, DRIVER };

        void enter(Phase next);
        std::vector<Button> getButtons() const;
        void draw();
        void updateMenu();
        void updateCountdown();
        void startRoutine();
        void prepareRoutine(const Routine& routine);
        void updateRunning();
        void updateLocked();
        void enterDriver();
        void updateDriver();
        void askToLeave(bool ask);
        bool canLeaveDriver() const;
        float getSeconds() const { return (pros::millis() - startTime) / 1000.0f; }

        Phase phase = Phase::SELECT;
        Touch touch;
        Selector selector;
        ControllerText text;
        std::optional<pros::Task> routineTask;
        std::atomic<bool> routineDone {true};
        std::uint32_t startTime = 0; // of the current phase
        float ranFor = 0; // seconds
        bool mustRestart = false; // a program had to be killed, so nothing else may be started
        bool isAskingToLeave = false; // MENU was tapped in DRIVER
        std::uint32_t askTime = 0;
        bool drawn = false;
};

extern MatchControl matchControl;

} // namespace match
