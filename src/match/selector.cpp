#include "match/selector.hpp"
#include <algorithm>
#include "match/dashboard.hpp"
#include "pros/screen.hpp"
#include "robot/devices.hpp"

namespace match {

constexpr int COLUMNS = 3;
constexpr int GAP = 6;
constexpr int BUTTON_WIDTH = 152;
constexpr int TOP = 26;
constexpr int GRID_HEIGHT = 168; // ends just above START and DRIVE

static bool isTool(const Routine& routine) { return routine.timeLimitMs == 0; } // tuning and testing

static int countRows(int buttons) { return (buttons + COLUMNS - 1) / COLUMNS; }

// Match programs fill the top rows. Tools start on a row of their own, the third or lower.
static Button getButton(int i, int selected) {
    const std::vector<Routine>& routines = getRoutines();
    const int tools = std::count_if(routines.begin(), routines.end(), isTool);
    const int toolRow = std::max(2, countRows(static_cast<int>(routines.size()) - tools));
    const int rowHeight = GRID_HEIGHT / std::max(3, toolRow + countRows(tools));

    const bool tool = isTool(routines[i]);
    const int toolsBefore = std::count_if(routines.begin(), routines.begin() + i, isTool);
    const int place = tool ? toolsBefore : i - toolsBefore; // among its own kind
    const int row = place / COLUMNS + (tool ? toolRow : 0);
    const std::uint32_t fill = i == selected ? color::GREEN : tool ? color::GRAY : color::BLUE;
    return {GAP + (place % COLUMNS) * (BUTTON_WIDTH + GAP), TOP + row * rowHeight,
            BUTTON_WIDTH, rowHeight - GAP, routines[i].name, fill};
}

// Rainbow "ultrathink" with a star, in the bottom right corner.
static void drawBadge() {
    using namespace pros;
    constexpr const char* TEXT = "ultrathink";
    constexpr std::array<std::uint32_t, 7> RAINBOW {0xEB5F57, 0xF58B57, 0xFAC35F,
                                                    0x91C882, 0x82AADC, 0x9B82C8, 0xC882B4};
    constexpr std::uint32_t STAR_COLOR = 0xD97757;
    constexpr int TEXT_X = 368, TEXT_Y = 214;
    constexpr int STAR_X = 354, STAR_Y = 223;

    // four crossing strokes, each two pixels thick
    constexpr std::array<std::array<int, 2>, 4> STROKES {{{8, 0}, {0, 8}, {6, 6}, {6, -6}}};
    screen::set_pen(STAR_COLOR);
    for (const auto& [dx, dy] : STROKES) {
        const int shiftX = dx == 0 ? 1 : 0, shiftY = dx == 0 ? 0 : 1;
        screen::draw_line(STAR_X - dx, STAR_Y - dy, STAR_X + dx, STAR_Y + dy);
        screen::draw_line(STAR_X - dx + shiftX, STAR_Y - dy + shiftY, STAR_X + dx + shiftX, STAR_Y + dy + shiftY);
    }
    screen::set_eraser(color::BLACK);
    for (int i = 0; TEXT[i] != '\0'; i++) {
        screen::set_pen(RAINBOW[i % RAINBOW.size()]);
        screen::print(E_TEXT_MEDIUM, TEXT_X + i * LETTER_WIDTH, TEXT_Y, "%c", TEXT[i]);
    }
    screen::set_pen(color::WHITE);
}

void Selector::select(int newIndex) {
    const int last = static_cast<int>(getRoutines().size()) - 1;
    newIndex = std::clamp(newIndex, 0, last);
    if (newIndex == index) return;
    const int previous = index;
    index = newIndex;
    getButton(previous, index).draw();
    getButton(index, index).draw();
}

void Selector::update(const Touch& touch) {
    constexpr std::uint32_t HEADER_INTERVAL_MS = 500;
    if (robot::controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) select(index + 1);
    if (robot::controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) select(index - 1);
    for (int i = 0; i < static_cast<int>(getRoutines().size()); i++)
        if (touch.tapped(getButton(i, index))) select(i);
    if (pros::millis() - headerTime >= HEADER_INTERVAL_MS) drawHeader();
}

void Selector::drawHeader() {
    headerTime = pros::millis();
    pros::screen::set_pen(color::WHITE);
    pros::screen::print(pros::E_TEXT_MEDIUM, GAP, 3, "battery %3d%%   hottest motor %2d C",
                        static_cast<int>(pros::battery::get_capacity()), hottestMotor());
}

void Selector::draw() {
    pros::screen::set_eraser(color::BLACK);
    pros::screen::erase();
    drawHeader();
    for (int i = 0; i < static_cast<int>(getRoutines().size()); i++) getButton(i, index).draw();
    drawBadge();
}

void ControllerText::set(std::size_t line, const std::string& text) {
    wanted[line] = text.substr(0, WIDTH);
    wanted[line].resize(WIDTH, ' ');
}

void ControllerText::update() {
    constexpr std::uint32_t SEND_INTERVAL_MS = 60;
    if (pros::millis() - lastSent < SEND_INTERVAL_MS) return;
    for (std::size_t line = 0; line < wanted.size(); line++) {
        if (wanted[line] == shown[line]) continue;
        lastSent = pros::millis();
        if (robot::controller.set_text(line, 0, wanted[line]) == 1) shown[line] = wanted[line];
        return;
    }
}

} // namespace match
