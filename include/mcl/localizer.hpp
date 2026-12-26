#pragma once
#include <array>
#include <atomic>
#include "mcl/particle_filter.hpp"

namespace mcl {

struct Status {
        Vec2 estimate, spread;
        Readings readings {};
        std::array<SensorReport, SENSOR_COUNT> reports {};
};

// Runs the particle filter in the background and eases LemLib's position toward it.
class Localizer {
    public:
        // Set the starting pose with chassis.setPose() first.
        // applyCorrections = false watches without touching LemLib (sensor test mode).
        void start(bool applyCorrections = true);
        void stop();
        bool isRunning() const { return active; }
        Status getStatus() const { return status; } // for display only
    private:
        void run();
        void step();
        void restartFromOdometry();

        ParticleFilter filter;
        Vec2 lastPosition;
        float lastTheta = 0;
        Status status;
        bool taskCreated = false;
        std::atomic<bool> active {false};
        std::atomic<bool> restart {false};
        std::atomic<bool> corrections {true};
};

extern Localizer localizer;

// One distance sensor right now, in inches with its correction applied. NaN = nothing seen.
float readInches(std::size_t index);

} // namespace mcl
