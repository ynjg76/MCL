#pragma once
#include <array>
#include <cstdint>
#include <string>
#include "autons.hpp"
#include "match/ui.hpp"

namespace match {

// Program list on the brain screen (tap) and controller (left/right arrows).
class Selector {
    public:
        void update(const Touch& touch); // call every loop while choosing
        void draw();
        const Routine& getSelected() const { return getRoutines()[index]; }
    private:
        void select(int newIndex);
        void drawHeader();
        int index = 0;
        std::uint32_t headerTime = 0;
};

// Sends text to the controller. The radio drops messages sent too close together, so this
// remembers what each line should say and sends one line at a time.
class ControllerText {
    public:
        void set(std::size_t line, const std::string& text);
        void update(); // call every loop
    private:
        static constexpr std::size_t WIDTH = 15;
        std::array<std::string, 3> wanted, shown;
        std::uint32_t lastSent = 0;
};

} // namespace match
