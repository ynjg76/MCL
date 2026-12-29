#include "match/sensor_test.hpp"
#include "mcl/localizer.hpp"
#include "robot/devices.hpp"
#include "robot/lift.hpp"

namespace match {

void runSensorTest() {
    robot::chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST); // so it can be pushed by hand
    mcl::localizer.start(false);
    while (robot::isEnabled()) {
        robot::driveArcade();
        robot::driveMechanisms();
        pros::delay(10);
    }
    mcl::localizer.stop();
}

} // namespace match
