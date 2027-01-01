#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include "fake/sim.hpp"
#include "autons.hpp"
#include "match/dashboard.hpp"
#include "match/match_control.hpp"
#include "match/run_log.hpp"
#include "mcl/localizer.hpp"
#include "robot/devices.hpp"
#include "robot/lift.hpp"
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

// Four different robots.
static const std::pair<const char*, sim::Plant> PLANTS[] {
    {"light", {.topSpeed = 76, .lateralTau = 0.08, .turnTau = 0.06, .turnRate = 750, .deadband = 5}},
    {"normal", {.topSpeed = 72, .lateralTau = 0.14, .turnTau = 0.11, .turnRate = 600, .deadband = 7}},
    {"heavy", {.topSpeed = 64, .lateralTau = 0.24, .turnTau = 0.20, .turnRate = 480, .deadband = 10}},
    {"sticky", {.topSpeed = 70, .lateralTau = 0.16, .turnTau = 0.13, .turnRate = 550, .deadband = 16}},
};

static void testTuner() {
    std::puts("Autotuner on four different robots");
    const auto print = [](const char* label, const Quality& q) {
        std::printf("  %-14s turn %4.0f ms, over %4.1f deg, final %4.2f | drive %4.0f ms, over %4.2f in, final %4.2f\n", label,
                    q.turnMs, q.turnOvershoot, q.turnError, q.driveMs, q.driveOvershoot, q.driveError);
    };
    bool allGood = true, neverWorse = true;
    for (const auto& [name, plant] : PLANTS) {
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

// ------------------------------------------------------------------- run log
static std::vector<std::string> readLines(const std::string& path) {
    std::vector<std::string> lines;
    std::ifstream file(path);
    for (std::string line; std::getline(file, line);) lines.push_back(line);
    return lines;
}

static std::vector<std::string> splitRow(const std::string& line) {
    std::vector<std::string> cells(1);
    for (const char letter : line) {
        if (letter == ',') cells.emplace_back();
        else cells.back() += letter;
    }
    return cells;
}

static void testRunLog() {
    std::puts("Run log");
    for (int i = 1; i <= 5; i++) std::remove(("logtest-run00" + std::to_string(i) + ".csv").c_str());
    static match::RunLog log("logtest-");
    static match::RunLog noCard("no-such-folder/");

    begin(-24, -46.8, 180);
    mcl::localizer.start();
    log.start("Log Test");
    chassis.moveToPoint(-24, -20, 3000, {.forwards = false}, false);
    pros::delay(500);
    check(log.getSavedNumber() == match::RunLog::NOT_SAVED_YET, "nothing is written while the program runs");
    const lemlib::Pose end = chassis.getPose();
    log.stop();
    pros::delay(200);
    check(log.getSavedNumber() == 1, "it saves when the program stops");

    const std::vector<std::string> lines = readLines("logtest-run001.csv");
    check(lines.size() > 20 && lines[0] == "program,Log Test", "the file names the program");
    const std::vector<std::string> header = splitRow(lines.at(1)), last = splitRow(lines.back());
    check(header.size() == 8 + 3 * config::DISTANCE_SENSORS.size() && header[8] == "front sees", "columns are labeled");
    const double firstTime = std::stod(splitRow(lines.at(2))[0]);
    bool isEven = firstTime < 0.15;
    for (std::size_t i = 2; i < lines.size(); i++) {
        const std::vector<std::string> row = splitRow(lines[i]);
        isEven = isEven && row.size() == header.size() && std::fabs(std::stod(row[0]) - firstTime - 0.05 * (i - 2)) < 0.02;
    }
    check(isEven, "one full row every 0.05 s");
    check(std::hypot(std::stod(last[1]) - end.x, std::stod(last[2]) - end.y) < 0.2, "position matches odometry");
    check(std::fabs(std::stod(last[8]) - world.rayToWall(0)) < 2 && last[10] == "used", "sensor readings match the walls");
    check(last[14].empty() && last[16] == "too far", "a sensor that sees nothing leaves a blank");

    mcl::localizer.stop();
    log.start("Second");
    pros::delay(300);
    log.start("Third"); // started again without a stop
    pros::delay(300);
    log.stop();
    pros::delay(200);
    check(log.getSavedNumber() == 3 && readLines("logtest-run002.csv").at(0) == "program,Second" &&
              readLines("logtest-run003.csv").at(0) == "program,Third",
          "each run gets its own file");
    check(readLines("logtest-run001.csv").size() == lines.size(), "older files are left alone");
    check(splitRow(readLines("logtest-run003.csv").at(2))[4].empty(), "MCL columns are blank when it is off");

    log.start("Long");
    pros::delay(200000);
    log.stop();
    pros::delay(200);
    check(readLines("logtest-run004.csv").size() == 2 + config::run_log::MAX_ROWS, "a long run stops recording when full");

    noCard.start("No card");
    pros::delay(300);
    noCard.stop();
    pros::delay(200);
    check(noCard.getSavedNumber() == match::RunLog::FAILED, "no SD card: reported, nothing breaks");
}

// ------------------------------------------------------------------ PID test
static bool screenShows(const std::string& text) {
    for (const auto& [position, shown] : world.screen)
        if (shown.find(text) != std::string::npos) return true;
    return false;
}

static void drawDashboard() {
    for (int i = 0; i < 10; i++) match::dashboard.update("TEST", 0);
}

static void testPidTest() {
    std::puts("PID test program");
    double farthestX = 0, farthestY = 0;
    bool allGood = true, allReturned = true;
    for (const auto& [name, plant] : PLANTS) {
        begin(0, 0, 0);
        world.plant = plant;
        tuner::tuneAngular();
        tuner::tuneLateral();
        begin(0, 0, 0);
        world.plant = plant;
        world.onMillisecond = [&] {
            farthestX = std::max(farthestX, world.x);
            farthestY = std::max(farthestY, world.y);
        };
        const std::uint32_t start = sim::now();
        tuner::testPid();
        world.onMillisecond = nullptr;
        drawDashboard();
        std::printf("  %s: took %u s, ended %.2f in and %.2f deg from the start\n", name, (sim::now() - start) / 1000,
                    std::hypot(world.x, world.y), std::fabs(deg(world.theta)));
        for (const auto& [position, shown] : world.screen)
            if (position.second >= 160) std::printf("    %s\n", shown.c_str());
        allGood = allGood && screenShows("Turns  good") && screenShows("Drives good");
        allReturned = allReturned && std::hypot(world.x, world.y) < 1.5 && std::fabs(deg(world.theta)) < 2;
    }
    check(farthestX > 22 && farthestY > 46, "it drives forward and to the side");
    check(allReturned, "it ends where it started");
    check(allGood, "tuned robots are reported as good");

    begin(0, 0, 0);
    robot::setGains(chassis.angularPID, {12, 0, 1});
    tuner::testPid();
    drawDashboard();
    check(screenShows("Turns  RETUNE"), "gains that make turns shake are reported");
    robot::setGains(chassis.angularPID, config::ANGULAR_GAINS);

    begin(0, 0, 0);
    pros::Task task([] { tuner::testPid(); });
    pros::delay(1000);
    robot::stopEverything();
    pros::delay(500);
    const double heading = world.theta;
    pros::delay(1000);
    drawDashboard();
    check(std::fabs(world.theta - heading) < 0.01 && screenShows("Stopped"), "stopping it stops the robot");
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
    check(toolRow > heightOf("Empty") && toolRow == heightOf("Tune Lateral") && toolRow == heightOf("PID Test") &&
              heightOf("Sensor Test") > toolRow,
          "tools sit below the match programs");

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
    check(screenShows("ang 2.00 0.00 12.0") && screenShows("lat 10.0 0.00 30.0"), "dashboard shows both sets of gains");
    check(screenShows("MCL  x"), "dashboard shows MCL when the program uses it");
    check(!textOverlaps(), "no overlapping text on the dashboard");

    pros::delay(3000);
    check(screenShows("STOPPED"), "it stops by itself when the path is done");
    check(screenShows("MCL  off") && screenShows("run not saved"), "the screen says when a run could not be saved");
    check(!textOverlaps(), "no overlapping text after a run");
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
    check(screenShows("ang 2.00") && screenShows("lat 10.0"), "driver control shows the gains too");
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
    tap("MENU");

    tap("PID Test");
    tap("START");
    pros::delay(5000);
    check(screenShows("Gains from") && !textOverlaps(), "PID test says where the gains came from");
    pros::delay(35000);
    check(screenShows("STOPPED") && screenShows("Turns") && screenShows("Drives"), "PID test ends with its results");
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

    for (int i = 0; i < 7; i++) press(pros::E_CONTROLLER_DIGITAL_RIGHT); // Sensor Test has no time limit
    press(pros::E_CONTROLLER_DIGITAL_A);
    world.stickY = 60;
    check(movementOver(22000) > 5, "tools are not cut off by the match limit");
    world.stickY = 0;
    press(pros::E_CONTROLLER_DIGITAL_A);
    press(pros::E_CONTROLLER_DIGITAL_B);

    for (int i = 0; i < 7; i++) press(pros::E_CONTROLLER_DIGITAL_LEFT);
    press(pros::E_CONTROLLER_DIGITAL_A);
    pros::delay(20500);
    world.stickY = 127;
    check(movementOver(1000) < 0.01, "locked after the autonomous period");
    press(pros::E_CONTROLLER_DIGITAL_X);
    check(movementOver(1000) > 20, "X gives the driver control");
    world.stickY = 0;
}

// ---------------------------------------------------------------------- lift
static double liftFastest = 0; // since the last holdButtons

// Runs driver control with these buttons held down.
static void holdButtons(std::initializer_list<pros::controller_digital_e_t> buttons, int ms) {
    for (const auto button : buttons) world.held[button] = world.buttons[button] = true;
    liftFastest = 0;
    for (int t = 0; t < ms; t += 10) {
        robot::driveMechanisms();
        pros::delay(10);
        liftFastest = std::max(liftFastest, std::fabs(world.liftSpeed));
    }
    world.held.clear();
    world.buttons.clear();
    robot::driveMechanisms();
}

constexpr auto UP = pros::E_CONTROLLER_DIGITAL_L2;
constexpr auto DOWN = pros::E_CONTROLLER_DIGITAL_L1;

static void testLiftZero() {
    std::puts("Lift finds its zero");
    robot::setEnabled(false);
    robot::lift.initialize();
    holdButtons({UP}, 1000);
    check(std::fabs(world.liftAngle - 6) < 0.5, "it stays still until the robot is started");
    robot::setEnabled(true);
    holdButtons({}, 3000);
    check(liftFastest > 1 && liftFastest < 30, "it presses down slowly");
    check(world.liftAngle < 0.3 && std::fabs(robot::lift.getAngle()) < 0.3, "all the way down reads 0");
}

static void testLiftDriving() {
    testLiftZero();
    std::puts("Lift driver control");
    for (const double topSpeed : {60, 120, 240}) {
        world.liftTopSpeed = topSpeed;
        world.liftPeak = 0;
        holdButtons({UP}, 4000);
        std::printf("  at %.0f deg/s: peak %.1f", topSpeed, world.liftPeak);
        check(world.liftPeak < 110 && world.liftAngle > 105, "holding L2 stops just short of 110");
        holdButtons({DOWN}, 4000);
        std::printf("  rests at %.1f\n", world.liftAngle);
        check(world.liftAngle < 3, "holding L1 brings it back down");
    }
    world.liftTopSpeed = 120;
    holdButtons({UP}, 600);
    pros::delay(200);
    const double released = world.liftAngle;
    pros::delay(2000);
    check(released > 20 && released < 100 && std::fabs(world.liftAngle - released) < 1, "it holds where L2 is let go");
    holdButtons({UP, DOWN}, 500);
    check(std::fabs(world.liftAngle - released) < 1, "both bumpers together do nothing");

    world.unplugged[config::lift::ROTATION_PORT] = true;
    holdButtons({UP}, 2000);
    check(std::fabs(world.liftAngle - released) < 3, "it will not move with the sensor unplugged");
    world.unplugged.clear();
    world.liftPeak = 0;
    holdButtons({UP}, 3000);
    check(world.liftPeak < 110 && world.liftAngle > 105, "the limit is still right after plugging it back in");

    robot::lift.moveTo(50);
    pros::delay(2000);
    check(std::fabs(world.liftAngle - 50) < 4, "autons can send it to an angle");
    robot::lift.moveTo(200);
    pros::delay(2000);
    check(world.liftPeak < 110, "autons cannot send it past the limit");

    robot::lift.moveTo(50);
    pros::delay(2000);
    const auto tap = [](pros::controller_digital_e_t button) {
        const double before = world.liftAngle;
        holdButtons({button}, 100);
        pros::delay(300);
        return world.liftAngle - before;
    };
    const double first = tap(UP), second = tap(UP), down = tap(DOWN);
    std::printf("  0.1 s taps: %.1f, %.1f, %.1f\n", first, second, down);
    check(first > 0.5 && first < 6, "a quick tap only nudges it up");
    check(std::fabs(second - first) < 1, "the next tap starts gently again");
    check(down < -0.5 && down > -6, "a quick tap only nudges it down");
    holdButtons({UP}, 300);
    holdButtons({DOWN}, 400);
    check(liftFastest > 70, "holding still gets up to speed");

    holdButtons({DOWN}, 300);
    robot::stopEverything();
    pros::delay(200);
    const double stopped = world.liftAngle;
    holdButtons({UP}, 1000);
    check(std::fabs(world.liftAngle - stopped) < 0.5, "STOP keeps it still");
}

static void testClaw() {
    std::puts("Claw");
    robot::setEnabled(false);
    robot::lift.initialize();
    check(world.pistons.count('A') && !world.pistons['A'], "the piston on port A stays in when the program opens");
    holdButtons({pros::E_CONTROLLER_DIGITAL_R1}, 200);
    check(!world.pistons['A'], "R1 does nothing until the robot is started");
    robot::setEnabled(true);
    holdButtons({pros::E_CONTROLLER_DIGITAL_R1}, 200);
    check(world.pistons['A'] && robot::claw.isClosed(), "R1 closes it, once per press");
    holdButtons({}, 200);
    check(world.pistons['A'], "it stays closed after R1 is let go");
    holdButtons({pros::E_CONTROLLER_DIGITAL_R1}, 200);
    check(!world.pistons['A'] && !robot::claw.isClosed(), "R1 again opens it");
}

// Takes about half of full power just to push the rubber bands down.
static void testLiftStrongBands() {
    world.liftBands = 60;
    testLiftZero();
    holdButtons({UP}, 4000);
    check(world.liftPeak < 110 && world.liftAngle > 105, "holding L2 stops just short of 110");
    holdButtons({DOWN}, 4000);
    check(world.liftAngle < 3, "holding L1 gets all the way back down");
}

// The program was started with the lift already up.
static void testLiftRaised() {
    world.liftAngle = 60;
    robot::setEnabled(false);
    robot::lift.initialize();
    pros::delay(500);
    robot::setEnabled(true);
    std::puts("Lift started in the air");
    holdButtons({UP}, 8000);
    holdButtons({UP}, 4000);
    check(world.liftPeak < 110 && world.liftAngle > 105, "it finds the bottom first, then stops short of 110");
}

// A wrong motor port sign makes "down" go up.
static void testLiftBackward() {
    std::puts("Lift motors wired backward");
    world.liftTopSpeed = -120;
    robot::setEnabled(false);
    robot::lift.initialize();
    pros::delay(500);
    robot::setEnabled(true);
    holdButtons({UP}, 5000);
    check(world.liftPeak < 25, "it stops instead of zeroing upward");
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
    if (wants("pid")) testPidTest();
    if (wants("gains")) testGainStorage();
    if (wants("log")) testRunLog();
    if (wants("match")) testMatchFlow();
    if (wants("touch")) testTouch();
    if (wants("lift")) testLiftDriving();
    if (wants("claw")) testClaw();
    if (wants("raised")) testLiftRaised();
    if (wants("bands")) testLiftStrongBands();
    if (wants("backward")) testLiftBackward();
    std::printf("%s\n", failures == 0 ? "ALL PASSED" : "SOME TESTS FAILED");
    std::fflush(stdout);
    std::_Exit(failures == 0 ? 0 : 1);
}
