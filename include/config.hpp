#pragma once
#include <array>
#include <cstdint>

// Every number that depends on the physical robot or field lives here.
// "MEASURE" = placeholder that must be replaced with a value from your robot.
//
// Robot frame:  +x = right, +y = forward, angles clockwise from forward (deg).
//               The origin is the TRACKING CENTER: the point the robot spins about.
// Field frame:  (0,0) = field center, heading 0 = +y, clockwise positive (LemLib's frame).
//               +y points from the audience to the head referee; the red drivers stand on the -x side.
//               Pinnacle is symmetric under a 180 degree rotation, so a BLUE robot runs the RED
//               coordinates unchanged: it just sees the field from the other end.
namespace config {

// ------------------------------------------------------------------ drivetrain
// Negative port = reversed. Order: 11W blue, 11W blue, 5.5W.
inline constexpr std::array<std::int8_t, 3> LEFT_DRIVE_PORTS {-3, -2, -1};
inline constexpr std::array<std::int8_t, 3> RIGHT_DRIVE_PORTS {8, 9, 10};
inline constexpr std::uint8_t HALF_WATT_MOTOR_INDEX = 2; // position of the 5.5W motor in the lists above
inline constexpr float DRIVE_RPM = 450; // 600 * 36 / 48
inline constexpr float DRIVE_WHEEL_DIAMETER = 3.25;
inline constexpr float TRACK_WIDTH = 9.5; // left wheel center to right wheel center
inline constexpr float HORIZONTAL_DRIFT = 2; // LemLib's recommended value for an all-omni drive

// ------------------------------------------------------------- odometry sensors
inline constexpr std::uint8_t IMU_PORT = 5;
inline constexpr std::uint8_t SECOND_IMU_PORT = 0; // 0 = not installed
inline constexpr float IMU_SCALE = 1.0042; // 10 turns read 3585
inline constexpr float SECOND_IMU_SCALE = 1.0;

// Negative port = reversed. Pushing the robot FORWARD must increase y at heading 0.
inline constexpr std::int8_t VERTICAL_ROTATION_PORT = 7;
inline constexpr float VERTICAL_WHEEL_DIAMETER = 2.125; // VEX's current "2 inch" omni measures 2.125
inline constexpr float VERTICAL_WHEEL_OFFSET = -0.5;
// Pushing the robot RIGHT must increase x at heading 0. If it decreases, flip the port sign.
inline constexpr std::int8_t HORIZONTAL_ROTATION_PORT = -4; 
inline constexpr float HORIZONTAL_WHEEL_DIAMETER = 2.25;
inline constexpr float HORIZONTAL_WHEEL_OFFSET = 3.5;

// ------------------------------------------------------------- distance sensors
struct DistanceSensorConfig {
        const char* name;
        std::uint8_t port;
        float x; // lens position, inches right of the tracking center
        float y; // lens position, inches in front of the tracking center
        float angleDeg; // direction it faces, clockwise from forward
        float scale; // true distance = reading * scale + bias
        float bias; // inches
};

inline constexpr std::array<DistanceSensorConfig, 4> DISTANCE_SENSORS {{
    {"front", 10, 0.0, 7.0, 0, 1.0, 0.0}, // MEASURE
    {"right", 11, 5.5, 0.0, 90, 1.0, 0.0}, // MEASURE
    {"back", 12, 0.0, -7.0, 180, 1.0, 0.0}, // MEASURE
    {"left", 13, -5.5, 0.0, 270, 1.0, 0.0}, // MEASURE
}};

// ----------------------------------------------------------------------- field
// Inside wall-to-wall distance. MEASURE your plywood field, and re-check at events.
inline constexpr float FIELD_INNER_X = 140.4;
inline constexpr float FIELD_INNER_Y = 140.4;

enum class Wall { POS_X, NEG_X, POS_Y, NEG_Y };

// Stretches of wall where a beam may hit something mounted in front of the wall.
// Read off the manual v4.0 field setting guide, so good to about an inch. Remove an entry if your
// sensors sit clear above or below that object.
struct WallMask {
        Wall wall;
        float center; // position along the wall
        float halfWidth;
};

inline constexpr std::array<WallMask, 12> WALL_MASKS {{
    {Wall::POS_Y, 0, 13.5},     {Wall::NEG_Y, 0, 13.5}, // rollers
    {Wall::POS_Y, -46.8, 13.5}, {Wall::NEG_Y, 46.8, 13.5},
    {Wall::POS_X, 35.1, 4.5},   {Wall::POS_X, -35.1, 4.5}, // loaders
    {Wall::NEG_X, 35.1, 4.5},   {Wall::NEG_X, -35.1, 4.5},
    {Wall::POS_X, 58.5, 5.5},   {Wall::POS_X, -58.5, 5.5}, // cups that start against the wall
    {Wall::NEG_X, 58.5, 5.5},   {Wall::NEG_X, -58.5, 5.5},
}};

// Goals, which grow taller as stacks are scored. Beams passing through one are ignored.
struct Obstacle {
        float x, y, radius;
};

inline constexpr std::array<Obstacle, 7> OBSTACLES {{
    {0, 0, 3.5},
    {0, 46.8, 3.5},
    {0, -46.8, 3.5},
    {46.8, 23.4, 3.5},
    {46.8, -23.4, 3.5},
    {-46.8, 23.4, 3.5},
    {-46.8, -23.4, 3.5},
}};

// ------------------------------------------------------------------------- MCL
namespace mcl {
inline constexpr int PARTICLES = 300;
inline constexpr int PERIOD_MS = 30;
inline constexpr float START_SIGMA = 1.0; // how far off you might place the robot, inches
inline constexpr float MOTION_NOISE = 0.08; // spread added per inch travelled
inline constexpr float RESAMPLE_JITTER = 0.04;
inline constexpr float SENSOR_SIGMA_BASE = 0.5; // inches
inline constexpr float SENSOR_SIGMA_SCALE = 0.025; // extra sigma per inch of distance
inline constexpr float SENSOR_LATENCY_S = 0.05; // typical age of a reading by the time it is used
inline constexpr float LATENCY_UNCERTAINTY = 0.6; // how wrong that age could be, as a fraction
inline constexpr float LIKELIHOOD_POWER = 0.4; // <1 because consecutive readings are not independent
inline constexpr float GATE_SIGMAS = 3.0; // reject readings further than this from expected
inline constexpr float MAX_GATE = 5; // ...or by more than this many inches, however unsure the filter is
inline constexpr float MIN_READING = 1.0; // inches (sensor minimum is 20 mm)
inline constexpr float MAX_WALL_DISTANCE = 68; // inches; must stay well under the sensor maximum, 2000 mm = 78.7 in
inline constexpr int MIN_CONFIDENCE = 30; // of 63; only meaningful above 200 mm
inline constexpr float MAX_INCIDENCE_DEG = 30; // reject beams hitting the wall at a shallower angle
inline constexpr float MAX_TURN_RATE_DEG_S = 60; // pause sensor updates while spinning faster
inline constexpr float CORRECTION_GAIN = 0.2; // fraction of the error fixed per cycle
inline constexpr float MAX_CORRECTION_STEP = 0.12; // inches per cycle, keeps LemLib's kD smooth
inline constexpr float MAX_SPREAD = 3.0; // do not correct an axis while less certain than this
inline constexpr float JUMP_RESET = 6.0; // pose moved this far in one cycle: someone called setPose
} // namespace mcl

// ------------------------------------------------------------------------- PID
// Used until the autotuner has written /usd/pid.txt.
struct Gains {
        float kP, kI, kD;
};

inline constexpr Gains LATERAL_GAINS {10, 0, 30};
inline constexpr Gains ANGULAR_GAINS {2, 0, 12};
inline constexpr const char* GAINS_FILE = "/usd/pid.txt";

namespace tuner {
inline constexpr int MAX_EVALUATIONS = 32; // test sets per axis
inline constexpr float MAX_WANDER = 72; // inches from the start before it aborts
} // namespace tuner

// ------------------------------------------------------------------ match timing
// Achieve manual v4.0: alliance autonomous = 20 s, solo coding match = 75 s, no field control.
// The margin covers pressing start slightly after the match timer begins.
inline constexpr int ALLIANCE_AUTON_MS = 20000;
inline constexpr int SOLO_CODING_MS = 75000;
inline constexpr int STOP_MARGIN_MS = 400;

// --------------------------------------------------------------------- run log
// Every program saves what it saw to the SD card as run001.csv, run002.csv and so on.
namespace run_log {
inline constexpr const char* FOLDER = "/usd/";
inline constexpr int PERIOD_MS = 50;
inline constexpr int MAX_ROWS = 3600; // 3 minutes
} // namespace run_log

// ------------------------------------------------------------------ lift and claw
// Lift angles are degrees on the rotation sensor. 0 = all the way down, positive = up.
namespace lift {
inline constexpr bool ENABLED = true;
inline constexpr std::array<std::int8_t, 2> PORTS {-12, 20}; // positive power must raise the lift
inline constexpr std::int8_t ROTATION_PORT = 6; // must count up as the lift rises
inline constexpr float MIN_ANGLE = 0;
inline constexpr float MAX_ANGLE = 110; // it over-centers past this
inline constexpr float STOP_MARGIN = 2; // stop this many degrees before either end
inline constexpr float SLOW_ZONE = 25; // start slowing this many degrees before stopping
inline constexpr float SLOW_POWER = 35; // power (of 127) left near the top. ZERO_POWER is used near the bottom
inline constexpr float MAX_POWER = 127;
// Pressing a bumper starts gently and builds up to MAX_POWER, so a quick tap only nudges the lift.
inline constexpr float START_POWER = 45; // raise it if quick taps do nothing, lower it if they jump too far
inline constexpr float BUILD_UP_MS = 400; // longer = finer control, shorter = quicker response
// When the robot starts, the lift presses down slowly until it stops moving. That spot becomes 0.
inline constexpr float ZERO_SPEED = 20; // degrees per second. It pushes harder until the lift moves this fast
inline constexpr float ZERO_POWER = 90; // hardest push (of 127). Must beat the rubber bands
// Only for Lift::moveTo in autons.
inline constexpr Gains GAINS {3, 0, 15}; // MEASURE
inline constexpr float TOLERANCE = 2; // degrees
} // namespace lift

namespace claw {
inline constexpr bool ENABLED = true;
inline constexpr char ADI_PORT = 'A'; // 3-wire port on the brain
inline constexpr bool CLOSED_WHEN_EXTENDED = true; // MEASURE
inline constexpr bool STARTS_CLOSED = false; // state the claw takes as soon as the program starts
} // namespace claw

} // namespace config
