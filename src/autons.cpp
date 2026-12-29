#include "autons.hpp"
#include "config.hpp"
#include "match/sensor_test.hpp"
#include "robot/devices.hpp"
#include "robot/lift.hpp"
#include "tuner/autotune.hpp"

using robot::chassis;

// Coordinates are from the RED side, looking down with the red drivers on the left (-x).
// On blue, run the same program: the field is identical when rotated 180 degrees.
//
// Motions return immediately, so call chassis.waitUntilDone() before moving a mechanism.
// Never write "while (true)" here: the routine has to be able to end.

// EXAMPLE PATHS ONLY. They drive clear of the starting loader and stop.
static void leftSide() 
{
    chassis.moveToPoint(-36, 35, 2000);
    chassis.turnToHeading(180, 1000);
    chassis.waitUntilDone();
}

static void rightSide() 
{
    chassis.moveToPoint(-36, -35, 2000);
    chassis.turnToHeading(0, 1000);
    chassis.waitUntilDone();
}

static void soloCoding() 
{ 

}

static void empty() {}

const std::vector<Routine>& getRoutines() {
    constexpr int ALLIANCE = config::ALLIANCE_AUTON_MS - config::STOP_MARGIN_MS;
    constexpr int SOLO = config::SOLO_CODING_MS - config::STOP_MARGIN_MS;
    static const std::vector<Routine> routines {
        // name, time limit, start pose, MCL, function
        {"Left", ALLIANCE, {-60, 35, 90}, true, leftSide},
        {"Right", ALLIANCE, {-60, -35, 90}, true, rightSide},
        {"Solo Coding", SOLO, {-60, 35, 90}, true, soloCoding},
        {"Empty", ALLIANCE, {0, 0, 0}, false, empty},
        {"Tune Angular", 0, {0, 0, 0}, false, tuner::tuneAngular},
        {"Tune Lateral", 0, {0, 0, 0}, false, tuner::tuneLateral},
        {"PID Test", 0, {0, 0, 0}, false, tuner::testPid},
        {"Sensor Test", 0, {-23.4, -46.8, 0}, false, match::runSensorTest},
    };
    return routines;
}
