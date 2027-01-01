#include "match/run_log.hpp"
#include <array>
#include <cmath>
#include <cstdio>
#include "robot/devices.hpp"

namespace match {

namespace cfg = config::run_log;

RunLog runLog;

constexpr int LAST_NUMBER = 999;

void RunLog::start(const char* name) {
    program = name;
    startTime = pros::millis();
    savedNumber = NOT_SAVED_YET;
    session++;
    recording = true;
    if (taskCreated) return;
    taskCreated = true;
    // Below the localizer and everything that drives the robot.
    pros::Task task([this] { run(); }, TASK_PRIORITY_DEFAULT - 2, TASK_STACK_DEPTH_DEFAULT, "Run log");
}

void RunLog::stop() { recording = false; }

void RunLog::run() {
    int current = 0;
    std::uint32_t wake = pros::millis();
    while (true) {
        const int latest = session;
        const bool isSameRun = latest == current;
        if (!rows.empty() && (!recording || !isSameRun)) {
            const int result = save();
            rows.clear();
            // If the next run has already started, this result would look like it belongs to that one.
            if (session == current) savedNumber = result;
            wake = pros::millis();
        }
        if (recording && isSameRun) record();
        else if (recording) { // new run: the first row comes next time, once MCL has restarted too
            current = latest;
            rowsProgram = program;
            rowsStart = startTime;
            rows.reserve(cfg::MAX_ROWS);
        }
        pros::Task::delay_until(&wake, cfg::PERIOD_MS);
    }
}

void RunLog::record() {
    if (rows.size() >= cfg::MAX_ROWS) return;
    const lemlib::Pose pose = robot::chassis.getPose();
    Row row {pros::millis() - rowsStart, pose.x, pose.y, pose.theta, mcl::localizer.isRunning(), {}};
    if (row.hasMcl) row.mcl = mcl::localizer.getStatus();
    else
        for (std::size_t i = 0; i < mcl::SENSOR_COUNT; i++) row.mcl.readings[i] = mcl::readInches(i);
    rows.push_back(row);
}

static bool exists(const std::string& path) {
    std::FILE* file = std::fopen(path.c_str(), "r");
    if (file == nullptr) return false;
    std::fclose(file);
    return true;
}

// Returns the number of the new file, or FAILED. Never overwrites an older run.
int RunLog::save() const {
    for (int number = 1; number <= LAST_NUMBER; number++) {
        std::array<char, 16> name {};
        std::snprintf(name.data(), name.size(), "run%03d.csv", number);
        const std::string path = std::string(folder) + name.data();
        if (!exists(path)) return write(path) ? number : FAILED;
    }
    return FAILED;
}

bool RunLog::write(const std::string& path) const {
    std::FILE* file = std::fopen(path.c_str(), "w");
    if (file == nullptr) return false;
    std::fprintf(file, "program,%s\nseconds,x,y,heading,mcl x,mcl y,mcl +/- x,mcl +/- y", rowsProgram);
    for (const auto& sensor : config::DISTANCE_SENSORS)
        std::fprintf(file, ",%s sees,%s expect,%s says", sensor.name, sensor.name, sensor.name);
    std::fputc('\n', file);
    for (const Row& row : rows) writeRow(file, row);
    const bool isOk = std::ferror(file) == 0;
    return std::fclose(file) == 0 && isOk;
}

void RunLog::writeRow(std::FILE* file, const Row& row) {
    std::fprintf(file, "%.2f,%.2f,%.2f,%.2f", row.time / 1000.0, row.x, row.y, row.heading);
    if (row.hasMcl)
        std::fprintf(file, ",%.2f,%.2f,%.2f,%.2f", row.mcl.estimate.x, row.mcl.estimate.y, row.mcl.spread.x,
                     row.mcl.spread.y);
    else std::fputs(",,,,", file);
    for (std::size_t i = 0; i < mcl::SENSOR_COUNT; i++) {
        if (std::isfinite(row.mcl.readings[i])) std::fprintf(file, ",%.1f", row.mcl.readings[i]);
        else std::fputc(',', file);
        if (row.hasMcl)
            std::fprintf(file, ",%.1f,%s", row.mcl.reports[i].expected, mcl::toString(row.mcl.reports[i].verdict));
        else std::fputs(",,", file);
    }
    std::fputc('\n', file);
}

} // namespace match
