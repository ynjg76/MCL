#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "fake/sim.hpp"
#include "autons.hpp"
#include "match/match_control.hpp"
#include "mcl/localizer.hpp"
#include "robot/devices.hpp"
#include "tuner/autotune.hpp"
#include "tuner/gain_search.hpp"

using robot::chassis;
using sim::world;

static int failures = 0;

static void check(bool ok, const char* what) {
    std::printf("  %s  %s\n", ok ? "pass" : "FAIL", what);
    if (!ok) failures++;
}

static double deg(double radians) { return radians * 180 / M_PI; }

static double truthError() { return std::hypot(chassis.getPose().x - world.x, chassis.getPose().y - world.y); }

static double headingError() { return std::fabs(chassis.getPose().theta - deg(world.theta)); }

// Puts the robot at a true pose while telling the code it is at a slightly different one.
static void begin(double x, double y, double heading, double placedX = 0, double placedY = 0) {
    mcl::localizer.stop();
    robot::stopEverything();
    pros::delay(500);
    world.plant = {};
    world.blockers.clear();
    world.unplugged.clear();
    world.place(x + placedX, y + placedY, heading);
    chassis.setPose(x, y, heading);
    pros::delay(100);
    robot::setEnabled(true);
}

// ------------------------------------------------------------------ odometry
static void testOdometryFrame() {
    std::puts("Odometry signs and offsets");
    begin(0, 0, 0);
    chassis.turnToHeading(170, 3000, {}, false);
    chassis.turnToHeading(-60, 3000, {}, false);
    pros::delay(300);
    check(truthError() < 0.2, "spinning in place leaves x/y in place");
    check(headingError() < 0.2, "heading matches truth");
    world.slide = 10; // shoved to the robot's right
    pros::delay(500);
    world.slide = 0;
    pros::delay(50);
    check(truthError() < 0.2, "a sideways shove is tracked in the right direction");
}

// ----------------------------------------------------------------------- MCL
static void driveRoute() {
    chassis.moveToPoint(-24, 40, 3000);
    chassis.turnToHeading(180, 1500);
    chassis.moveToPoint(-24, -40, 4000);
    chassis.turnToHeading(90, 1500);
    chassis.moveToPoint(22, -40, 3000);
    chassis.turnToHeading(0, 1500);
    chassis.moveToPoint(22, 34, 4000);
    chassis.moveToPoint(22, 12, 3000, {.forwards = false});
    chassis.waitUntilDone();
    pros::delay(200);
}

struct RouteResult {
        double worst = 0, mean = 0;
};

static RouteResult runRoutes(bool useMcl, int count, const std::function<void(std::minstd_rand&)>& disturb,
                             int seed = 99) {
    RouteResult result;
    std::minstd_rand random(seed * 7919);
    std::uniform_real_distribution<double> u(-1, 1);
    for (int i = 0; i < count; i++) {
        begin(-60, 40, 90, 1.5 * u(random), 1.5 * u(random));
        world.plant.wheelScale = 1 + 0.03 * u(random);
        world.plant.sideScale = 1 + 0.03 * u(random);
        world.plant.imuDrift = 0.03 * u(random);
        world.plant.distanceNoise = 0.015;
        world.plant.distanceDelayMs = 33 * (random() % 3); // readings are 17, 50 or 83 ms old on average
        disturb(random);
        if (useMcl) mcl::localizer.start();
        driveRoute();
        result.worst = std::max(result.worst, truthError());
        result.mean += truthError() / count;
    }
    return result;
}

static void testMclAccuracy() {
    constexpr int RUNS = 25;
    const auto report = [](const char* name, RouteResult r) {
        std::printf("  %-34s mean error %.2f in, worst %.2f in\n", name, r.mean, r.worst);
    };
    const auto clean = [](std::minstd_rand&) {};
    // Three different sensors get blocked at different times by things the map does not know about.
    const auto cluttered = [](std::minstd_rand& random) {
        for (int i = 0; i < 3; i++) {
            const std::uint32_t from = sim::now() + random() % 8000, to = from + 2500;
            const double at = 5 + random() % 25;
            world.blockers[i] = [=](double d) { return sim::now() > from && sim::now() < to ? std::min(d, at) : d; };
        }
    };
    std::puts("MCL on a 250 in route (placed up to 1.5 in off, encoders up to 3% off)");
    const RouteResult without = runRoutes(false, RUNS, clean);
    report("odometry only", without);
    const RouteResult with = runRoutes(true, RUNS, clean);
    report("MCL", with);
    const RouteResult blocked = runRoutes(true, RUNS, cluttered);
    report("MCL, 3 sensors blocked at times", blocked);
    check(with.mean < without.mean / 2, "MCL at least halves the error");
    check(with.worst < 1.5, "MCL stays within 1.5 in");
    check(blocked.mean < without.mean / 2, "MCL still halves the error with sensors blocked");
    check(blocked.worst < 6, "blocked sensors do not throw it off"); // worst seen over 1200 runs: 4.9
}

// With one side blind there are stretches where an axis cannot be seen at all. MCL cannot fix those,
// so the bar is that it helps overall and the error never exceeds what the encoders alone would drift
// while blind, plus normal MCL error. On this route y goes unseen for up to 58 in. Without the right
// sensor x is never seen at all, so the 1.5 in placement error and all 82 in of x travel remain.
static void testDeadSensor(int index) {
    const auto unplug = [=](std::minstd_rand&) { world.unplugged[config::DISTANCE_SENSORS[index].port] = true; };
    double meanWithout = 0, meanWith = 0, worst = 0;
    constexpr int RUNS = 20;
    for (int seed = 1; seed <= RUNS; seed++) {
        const double without = runRoutes(false, 1, unplug, seed).worst;
        const double with = runRoutes(true, 1, unplug, seed).worst;
        meanWithout += without / RUNS;
        meanWith += with / RUNS;
        worst = std::max(worst, with);
    }
    std::printf("Unplugged %s sensor: odometry %.2f in, MCL %.2f in, worst %.2f in\n",
                config::DISTANCE_SENSORS[index].name, meanWithout, meanWith, worst);
    check(meanWith < 0.7 * meanWithout, "MCL still helps");
    const double blindDrift = index == 1 ? 1.5 + 82 * 0.03 : 58 * 0.03;
    check(worst < blindDrift + 0.42, "error stays within the blind-stretch limit");
}

static void testMclSafety() {
    std::puts("MCL safety");
    begin(-24, 40, 0);
    mcl::localizer.start();
    for (int i = 0; i < 4; i++) world.blockers[i] = [](double) { return 12.0; };
    pros::delay(5000);
    check(truthError() < 0.5, "all four sensors blocked while parked: position holds");

    begin(-24, 40, 0, 1.5, -1.5);
    mcl::localizer.start();
    for (int i = 0; i < 6; i++) chassis.turnToHeading(i % 2 ? 0 : 150, 1500);
    chassis.waitUntilDone();
    pros::delay(300);
    check(headingError() < 0.1, "corrections never disturb the heading");

    begin(-24, 40, 180);
    mcl::localizer.start();
    chassis.moveToPoint(-24, -20, 3000);
    pros::delay(400);
    world.unplugged[std::abs(config::VERTICAL_ROTATION_PORT)] = true;
    pros::delay(200);
    world.unplugged.clear();
    chassis.waitUntilDone();
    const lemlib::Pose pose = chassis.getPose();
    check(std::isfinite(pose.x) && std::hypot(pose.x + 24, pose.y + 20) < 20, "loose encoder cable: position stays sane");

    begin(0, 0, 0);
    chassis.turnToHeading(90, 1500);
    pros::delay(100);
    world.unplugged[config::IMU_PORT] = true;
    pros::delay(100);
    world.unplugged.clear();
    chassis.waitUntilDone();
    check(std::isfinite(chassis.getPose().theta), "loose inertial cable: heading stays finite");
}

// --------------------------------------------------------------------- tuner
struct Quality {
        double turnMs = 0, turnOvershoot = 0, turnError = 0, driveMs = 0, driveOvershoot = 0, driveError = 0;
};

static double timeMotion(const std::function<double()>& remaining, double& overshoot, double tolerance) {
    const std::uint32_t start = sim::now();
    std::uint32_t lastOutside = start, end = 0;
    while (end == 0 || sim::now() - end < 250) {
        if (std::fabs(remaining()) > tolerance) lastOutside = sim::now();
        overshoot = std::max(overshoot, -remaining());
        if (end == 0 && !chassis.isInMotion()) end = sim::now();
        pros::delay(5);
    }
    return lastOutside - start;
}

static Quality measure() {
    Quality q;
    const sim::Plant plant = world.plant;
    for (const double turn : {30, 90, 150}) { // not the angles used for tuning
        begin(0, 0, 0);
        world.plant = plant;
        chassis.turnToHeading(turn, 2500);
        const auto remaining = [&] { return turn - deg(world.theta); };
        q.turnMs += timeMotion(remaining, q.turnOvershoot, 1.5) / 3;
        q.turnError = std::max(q.turnError, std::fabs(remaining()));
    }
    for (const double distance : {12, 36, 60}) {
        begin(0, 0, 0);
        world.plant = plant;
        chassis.moveToPoint(0, distance, 3500);
        const auto remaining = [&] { return distance - world.y; };
        q.driveMs += timeMotion(remaining, q.driveOvershoot, 0.75) / 3;
        q.driveError = std::max(q.driveError, std::fabs(remaining()));
    }
    return q;
}

static void testTuner() {
    std::puts("Autotuner on four different robots");
    const sim::Plant light {.topSpeed = 76, .lateralTau = 0.08, .turnTau = 0.06, .turnRate = 750, .deadband = 5};
    const sim::Plant normal {.topSpeed = 72, .lateralTau = 0.14, .turnTau = 0.11, .turnRate = 600, .deadband = 7};
    const sim::Plant heavy {.topSpeed = 64, .lateralTau = 0.24, .turnTau = 0.20, .turnRate = 480, .deadband = 10};
    const sim::Plant sticky {.topSpeed = 70, .lateralTau = 0.16, .turnTau = 0.13, .turnRate = 550, .deadband = 16};
    const std::pair<const char*, sim::Plant> plants[] {{"light", light}, {"normal", normal}, {"heavy", heavy}, {"sticky", sticky}};
    const auto print = [](const char* label, const Quality& q) {
        std::printf("  %-14s turn %4.0f ms, over %4.1f deg, final %4.2f | drive %4.0f ms, over %4.2f in, final %4.2f\n", label,
                    q.turnMs, q.turnOvershoot, q.turnError, q.driveMs, q.driveOvershoot, q.driveError);
    };
    bool allGood = true, neverWorse = true;
    for (const auto& [name, plant] : plants) {
        begin(0, 0, 0);
        world.plant = plant;
        const Quality before = measure();
        begin(0, 0, 0);
        world.plant = plant;
        const std::uint32_t start = sim::now();
        tuner::tuneAngular();
        const std::uint32_t middle = sim::now();
        tuner::tuneLateral();
        std::printf("  %s: angular took %u s, lateral %u s\n", name, (middle - start) / 1000, (sim::now() - middle) / 1000);
        const Quality after = measure();
        print("  defaults", before);
        print("  tuned", after);
        allGood = allGood && after.turnError < 2 && after.driveError < 1 && after.turnOvershoot < 6 && after.driveOvershoot < 2;
        neverWorse = neverWorse && after.turnMs + after.driveMs < 1.1 * (before.turnMs + before.driveMs);
    }
    check(allGood, "tuned robots land within 2 deg / 1 in with little overshoot");
    check(neverWorse, "tuning never makes a robot slower");

    begin(0, 0, 0);
    pros::Task task([] { tuner::tuneAngular(); });
    pros::delay(2000);
    robot::stopEverything();
    pros::delay(500);
    const double heading = world.theta;
    pros::delay(1000);
    check(std::fabs(world.theta - heading) < 0.01, "stopping mid-tune stops the robot");
}

static void testGainStorage() {
    std::puts("Gain storage");
    const char* path = "gains-test.txt";
    check(tuner::saveGains(path, {{9.5, 0, 41}, {2.25, 0, 14.5}}), "saves");
    const auto loaded = tuner::loadGains(path);
    check(loaded && loaded->lateral.kD == 41 && loaded->angular.kP == 2.25f, "loads the same values");
    std::FILE* file = std::fopen(path, "w");
    std::fputs("lateral 9.5 nan 41\nangular 2", file);
    std::fclose(file);
    check(!tuner::loadGains(path), "rejects a damaged file");
    std::remove(path);
    check(!tuner::loadGains(path), "missing file falls back to config.hpp");
}

// ---------------------------------------------------------------- match flow
static double travelled = 0;

static void press(pros::controller_digital_e_t button) {
    world.buttons[button] = true;
    pros::delay(60);
}

static double movementOver(int ms) {
    travelled = 0;
    pros::delay(ms);
    return travelled;
}

static bool screenShows(const std::string& text) {
    for (const auto& [position, shown] : world.screen)
        if (shown.find(text) != std::string::npos) return true;
    return false;
}

static int heightOf(const std::string& label) {
    for (const auto& [position, shown] : world.screen)
        if (shown == label) return position.second;
    return -1;
}

static bool textOverlaps() {
    constexpr int HEIGHT = 18;
    for (auto a = world.screen.begin(); a != world.screen.end(); ++a)
        for (auto b = std::next(a); b != world.screen.end(); ++b) {
            const auto [ax, ay] = a->first;
            const auto [bx, by] = b->first;
            const int aEnd = ax + 10 * static_cast<int>(a->second.size());
            const int bEnd = bx + 10 * static_cast<int>(b->second.size());
            if (ax < bEnd && bx < aEnd && std::abs(ay - by) < HEIGHT) {
                std::printf("  overlap: '%s' and '%s'\n", a->second.c_str(), b->second.c_str());
                return true;
            }
        }
    return false;
}

// Touches the button with this label, wherever it is. A slow finger, on a screen that keeps
// counting presses while it is down: every tap must still count only once.
static void tap(const std::string& label) {
    constexpr int REPEATS = 12, REPEAT_MS = 50;
    pros::delay(350);
    for (const auto& [position, shown] : world.screen) {
        if (shown != label) continue;
        world.touchX = position.first + 5;
        world.touchY = position.second + 5;
        world.touching = true;
        for (int i = 0; i < REPEATS; i++) {
            world.touchCount++;
            pros::delay(REPEAT_MS);
        }
        world.touching = false;
        pros::delay(200);
        return;
    }
    check(false, ("button is on the screen: " + label).c_str());
}

static void testTouch() {
    std::puts("Brain screen");
    begin(-60, 35, 90);
    robot::stopEverything();
    world.onMillisecond = [] { travelled += (std::fabs(world.speed) + std::fabs(world.spin)) * 0.001; };
    world.motorHeat[std::abs(config::LEFT_DRIVE_PORTS[1])] = 57;
    world.unplugged[std::abs(config::RIGHT_DRIVE_PORTS[1])] = true;
    pros::Task task([] { match::matchControl.run(); });
    pros::delay(500);
    check(screenShows("hottest motor 57 C"), "menu shows the hottest motor");
    check(!textOverlaps(), "no overlapping text on the menu");
    const int toolRow = heightOf("Tune Angular");
    check(toolRow > heightOf("Empty") && toolRow == heightOf("Tune Lateral") && toolRow == heightOf("Sensor Test"),
          "tools share a row below the match programs");

    tap("START");
    check(screenShows("STARTS IN 3"), "START counts down");
    check(movementOver(1000) < 0.01, "nothing moves during the countdown");
    tap("CANCEL");
    check(movementOver(4000) < 0.01 && screenShows("START"), "CANCEL goes back to the menu and stays there");

    tap("Right");
    tap("START");
    check(movementOver(3300) > 5, "START runs the tapped program");
    check(screenShows("Right          RUNNING"), "dashboard names the program");
    check(screenShows("57") && screenShows("--"), "dashboard shows motor heat and an unplugged motor");
    check(screenShows("MCL  x"), "dashboard shows MCL when the program uses it");
    check(!textOverlaps(), "no overlapping text on the dashboard");

    pros::delay(3000);
    check(screenShows("STOPPED"), "it stops by itself when the path is done");
    tap("MENU");
    tap("Sensor Test");
    tap("START");
    pros::delay(3500);
    world.stickY = 60;
    check(movementOver(1000) > 5, "a tool starts from the screen");
    tap("STOP");
    pros::delay(700);
    check(movementOver(1000) < 0.01, "STOP stops it");
    world.stickY = 0;

    tap("DRIVE");
    world.stickY = 60;
    check(movementOver(1000) > 5, "DRIVE gives the driver control");
    check(screenShows("MCL  off") && screenShows("front"), "distance sensors still show with MCL off");
    tap("MENU");
    check(movementOver(1000) > 5 && screenShows("LEAVE"), "MENU asks first and the robot keeps driving");
    check(!textOverlaps(), "no overlapping text while it asks");
    tap("KEEP DRIVING");
    check(movementOver(1000) > 5 && !screenShows("LEAVE"), "KEEP DRIVING goes back to one button");
    tap("MENU");
    pros::delay(4500);
    check(movementOver(1000) > 5 && !screenShows("LEAVE"), "the question goes away by itself");
    for (int i = 0; i < 30; i++) { // something resting on MENU, counted as many presses
        world.touchCount++;
        pros::delay(100);
    }
    check(movementOver(1000) > 5, "repeated touches in one spot do not leave driver control");
    pros::delay(4500);
    tap("MENU");
    tap("LEAVE");
    pros::delay(500);
    check(movementOver(1000) < 0.01 && screenShows("START"), "MENU then LEAVE returns to the menu, locked");
    world.stickY = 0;

    tap("Tune Angular");
    tap("START");
    pros::delay(20000);
    check(screenShows("Tuning angular") && screenShows("odom x"), "tuner shows progress on the dashboard");
    tap("STOP");
    pros::delay(500);
    check(screenShows("Stopped. Kept the old gains."), "stopping the tuner keeps the old gains");
    check(!world.textLeftScreen, "no text runs off the screen");
}

static void testMatchFlow() {
    std::puts("Match flow without field control");
    begin(-60, 35, 90);
    robot::stopEverything();
    world.onMillisecond = [] { travelled += (std::fabs(world.speed) + std::fabs(world.spin)) * 0.001; };
    pros::Task task([] { match::matchControl.run(); });
    pros::delay(500);
    world.stickY = 127;
    check(movementOver(1000) < 0.01, "sticks do nothing before the match");
    world.stickY = 0;

    press(pros::E_CONTROLLER_DIGITAL_A);
    check(movementOver(1500) > 5, "A starts the selected auton");
    press(pros::E_CONTROLLER_DIGITAL_A);
    pros::delay(700);
    world.stickY = 127;
    check(movementOver(3000) < 0.01, "A stops it, and it stays stopped");
    world.stickY = 0;
    press(pros::E_CONTROLLER_DIGITAL_B);

    for (int i = 0; i < 6; i++) press(pros::E_CONTROLLER_DIGITAL_RIGHT); // Sensor Test has no time limit
    press(pros::E_CONTROLLER_DIGITAL_A);
    world.stickY = 60;
    check(movementOver(22000) > 5, "tools are not cut off by the match limit");
    world.stickY = 0;
    press(pros::E_CONTROLLER_DIGITAL_A);
    press(pros::E_CONTROLLER_DIGITAL_B);

    for (int i = 0; i < 6; i++) press(pros::E_CONTROLLER_DIGITAL_LEFT);
    press(pros::E_CONTROLLER_DIGITAL_A);
    pros::delay(20500);
    world.stickY = 127;
    check(movementOver(1000) < 0.01, "locked after the autonomous period");
    press(pros::E_CONTROLLER_DIGITAL_X);
    check(movementOver(1000) > 20, "X gives the driver control");
    world.stickY = 0;
}

int main(int argc, char** argv) {
    robot::setEnabled(true);
    robot::initializeDrive();
    const auto wants = [&](const char* name) { return argc < 2 || std::strcmp(argv[1], name) == 0; };
    if (wants("odom")) testOdometryFrame();
    if (wants("mcl")) testMclAccuracy();
    for (int i = 0; i < 4; i++)
        if (wants((std::string("dead") + std::to_string(i)).c_str())) testDeadSensor(i);
    if (wants("safety")) testMclSafety();
    if (wants("tuner")) testTuner();
    if (wants("gains")) testGainStorage();
    if (wants("match")) testMatchFlow();
    if (wants("touch")) testTouch();
    std::printf("%s\n", failures == 0 ? "ALL PASSED" : "SOME TESTS FAILED");
    std::fflush(stdout);
    std::_Exit(failures == 0 ? 0 : 1);
}
