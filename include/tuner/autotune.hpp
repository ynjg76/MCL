#pragma once

namespace tuner {

// Loads gains saved by an earlier tuning run. Returns false if config.hpp's are in use.
bool applySavedGains();

// Spins in place, about 3 x 3 ft of clear floor. Tune this one first.
void tuneAngular();

// Drives up to 4 ft forward from the start and back. Needs good angular gains.
void tuneLateral();

// Runs turns, straight drives and diagonals with the gains in use and shows how accurate they were.
// Changes nothing. Has to start at 0, 0, 0. Needs 4 ft in front and 2 ft to the right.
void testPid();

} // namespace tuner
