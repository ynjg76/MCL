#include "match/ui.hpp"
#include <string>
#include "pros/rtos.hpp"
#include "pros/screen.hpp"

namespace match {

void Button::draw() const {
    using namespace pros;
    constexpr int TEXT_HEIGHT = 18;
    const std::string text = std::string(label).substr(0, width / LETTER_WIDTH);
    const int textWidth = static_cast<int>(text.size()) * LETTER_WIDTH;
    screen::set_pen(color);
    screen::fill_rect(x, y, x + width, y + height);
    screen::set_pen(color::WHITE);
    screen::set_eraser(color); // text background
    screen::print(E_TEXT_MEDIUM, x + (width - textWidth) / 2, y + (height - TEXT_HEIGHT) / 2, "%s", text.c_str());
    screen::set_eraser(color::BLACK);
}

void Touch::update() {
    constexpr std::uint32_t IGNORE_AFTER_CLEAR_MS = 300; // a double tap must not press the next screen too
    constexpr std::uint32_t LIFTED_MS = 100;
    isNewPress = false;
    const pros::screen_touch_status_s_t touch = pros::screen::touch_status();
    if (touch.touch_status == pros::E_TOUCH_ERROR) return;
    const bool pressed = lastPressCount >= 0 && touch.press_count != lastPressCount;
    lastPressCount = touch.press_count;
    // The press count can keep climbing while a finger stays down, so only the first press after
    // the finger was off the screen counts. Otherwise a slow tap also presses the next screen.
    const std::uint32_t now = pros::millis();
    const bool wasLifted = now - lastTouchTime >= LIFTED_MS;
    if (pressed || touch.touch_status != pros::E_TOUCH_RELEASED) lastTouchTime = now;
    if (!pressed || !wasLifted || now - clearTime < IGNORE_AFTER_CLEAR_MS) return;
    isNewPress = true;
    startX = touch.x;
    startY = touch.y;
}

void Touch::clear() {
    isNewPress = false;
    clearTime = pros::millis();
}

} // namespace match
