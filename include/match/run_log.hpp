#pragma once
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>
#include "mcl/localizer.hpp"

namespace match {

// Records position, MCL and the distance sensors while a program runs, for looking at afterwards.
// Rows are kept in memory and only written to the SD card once the program stops, so a slow card
// can never hold up driving.
class RunLog {
    public:
        static constexpr int NOT_SAVED_YET = 0, FAILED = -1;

        explicit RunLog(const char* folder = config::run_log::FOLDER) : folder(folder) {}

        void start(const char* program); // program must stay valid, like the names in autons.cpp
        void stop(); // saves in the background

        // The number in the last run's file name, or NOT_SAVED_YET or FAILED.
        int getSavedNumber() const { return savedNumber; }
    private:
        struct Row {
                std::uint32_t time; // ms since the program started
                float x, y, heading;
                bool hasMcl;
                mcl::Status mcl;
        };

        void run();
        void record();
        int save() const;
        bool write(const std::string& path) const;
        static void writeRow(std::FILE* file, const Row& row);

        const char* folder;
        std::atomic<const char*> program {""};
        std::atomic<std::uint32_t> startTime {0};
        std::atomic<int> session {0}; // goes up with every start
        std::atomic<bool> recording {false};
        std::atomic<int> savedNumber {NOT_SAVED_YET};
        bool taskCreated = false;

        // Only touched by the log's own task.
        std::vector<Row> rows;
        const char* rowsProgram = "";
        std::uint32_t rowsStart = 0;
};

extern RunLog runLog;

} // namespace match
