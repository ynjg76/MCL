#pragma once
#include <atomic>
#include <cstdint>
#include <vector>
#include "config.hpp"

namespace robot {

// Double reverse four bar. Finds its own zero the first time the robot is enabled, by pressing
// down slowly until it stops. Never drives past the limits in config::lift.
class Lift {
    public:
        void initialize();
        void drive(int direction); // +1 = up, -1 = down, 0 = hold here
        void moveTo(float degrees); // for autons, kept inside the limits
        bool isSettled() const;
        void waitUntilSettled(int timeoutMs) const;
        void hold(); // brake the motors where they are
        float getAngle() const { return angle; }
        bool isSensorOk() const { return sensorOk; }
        bool isZeroed() const { return zeroed; }
        std::vector<double> getTemperatures() const; // Celsius, empty while the lift is off
    private:
        enum class Mode { HOLD, DRIVE, TARGET };

        void update();
        void findZero(float position);
        float drivePower(int newDirection); // builds up while a bumper is held
        std::atomic<Mode> mode {Mode::HOLD};
        std::atomic<int> direction {0};
        std::atomic<float> target {0};
        std::atomic<float> angle {0};
        std::atomic<bool> sensorOk {false};
        std::atomic<bool> zeroed {false};
        float speed = 0; // degrees per second
        int drivenDirection = 0; // of the current press, 0 = not pressed
        std::uint32_t drivenSince = 0;
        float zero = 0; // sensor position when all the way down
        float push = 0; // power, while finding zero
        float startPosition = 0; // while finding zero
        float lastPosition = 0; // while finding zero
        std::uint32_t lastMoved = 0; // while finding zero, 0 = not started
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

// Driver controls: hold L2/L1 = lift up/down, R1 = claw.
void driveMechanisms();

} // namespace robot
