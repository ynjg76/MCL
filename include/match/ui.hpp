#pragma once
#include <cstdint>

namespace match {

namespace color {
constexpr std::uint32_t BLACK = 0x000000;
constexpr std::uint32_t WHITE = 0xFFFFFF;
constexpr std::uint32_t BLUE = 0x1F4E8C;
constexpr std::uint32_t GRAY = 0x5A5A5A;
constexpr std::uint32_t GREEN = 0x1E8E3E;
constexpr std::uint32_t AMBER = 0xB26A00;
constexpr std::uint32_t RED = 0xB3261E;
} // namespace color

constexpr int LETTER_WIDTH = 10; // E_TEXT_MEDIUM, in pixels

struct Button {
        int x, y, width, height;
        const char* label;
        std::uint32_t color;

        void draw() const;
        bool contains(int px, int py) const {
            return px >= x && px < x + width && py >= y && py < y + height;
        }
};

// Brain screen touches. Call update() once per loop, then ask about buttons.
class Touch {
    public:
        void update();
        void clear(); // forget the current touch, so it cannot press something on the next screen
        bool tapped(const Button& button) const { return isNewPress && button.contains(startX, startY); }
        bool heldFor(const Button& button, std::uint32_t ms) const;
    private:
        std::int32_t lastPressCount = -1;
        std::uint32_t pressTime = 0;
        std::uint32_t clearTime = 0;
        int startX = 0, startY = 0;
        bool isNewPress = false;
        bool isDown = false;
};

} // namespace match
