#pragma once
#include <array>
#include <cstddef>

namespace match {

// Live robot information, shown on the brain while any program or driver control is active:
// position, MCL, distance sensors, motor heat, and two lines of text a program can set.
class Dashboard {
    public:
        void open(const char* title); // clears the screen
        void update(const char* state, float seconds); // call every loop, draws one piece at a time

        // Shows text from a running program, for example dashboard.setMessage(0, "step %d", n).
        void setMessage(std::size_t line, const char* format, ...) __attribute__((format(printf, 3, 4)));
        void clearMessages();
    private:
        static constexpr std::size_t MESSAGE_SIZE = 48; // the width of the screen
        // No lock: a program can be stopped at any point, and must not take a lock with it.
        std::array<std::array<char, MESSAGE_SIZE>, 2> messages {};
        const char* title = "";
        int part = 0;
};

extern Dashboard dashboard;

// Temperature of the hottest motor in Celsius, or 0 if none are connected.
int hottestMotor();

} // namespace match
