#pragma once

namespace match {

// Lets you drive or push the robot while the dashboard shows what every sensor thinks.
// MCL only watches here, so the odometry numbers are uncorrected and good for measuring offsets.
void runSensorTest();

} // namespace match
