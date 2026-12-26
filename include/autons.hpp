#pragma once
#include <vector>
#include "lemlib/pose.hpp"

struct Routine {
        const char* name;
        int timeLimitMs; // 0 = no limit (tuning and testing)
        lemlib::Pose start; // where the robot is placed, in LemLib coordinates (heading in degrees)
        bool useMcl;
        void (*run)();
};

// Everything the selector offers, in order. Add new programs in autons.cpp.
const std::vector<Routine>& getRoutines();
