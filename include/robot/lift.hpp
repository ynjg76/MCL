#pragma once
#include <atomic>
#include <cstddef>
#include <vector>
#include "config.hpp"

namespace robot {

// Double reverse four bar. Angles are arm degrees from horizontal, positive up.
class Lift {
    public:
        void initialize(); // the lift must be all the way down
        void moveTo(float armAngle); // clamped to the travel limits
        void moveToPreset(std::size_t index);
        void stepPreset(int direction); // +1 = next preset up, -1 = next preset down
        bool isSettled() const;
        void waitUntilSettled(int timeoutMs) const;
        void hold(); // brake the motors where they are
        float getAngle() const { return angle; }
        std::vector<double> getTemperatures() const; // Celsius, empty while mechanisms are off
    private:
        void update();
        std::atomic<float> target {0};
        std::atomic<float> angle {0};
        std::atomic<std::size_t> preset {0};
        std::atomic<bool> sensorOk {false};
};

class Claw {
    public:
        void set(bool closed);
        void toggle() { set(!closed); }
        bool isClosed() const { return closed; }
    private:
        std::atomic<bool> closed {config::claw::STARTS_CLOSED};
};

extern Lift lift;
extern Claw claw;

// Driver controls: L1/L2 = lift preset up/down, R1 = claw.
void driveMechanisms();

} // namespace robot
