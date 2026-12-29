#pragma once
// Stand-in for PROS on a computer: virtual time, cooperative tasks and a simulated robot.
// Task switches happen only in delay() and Mutex::take(), so runs are repeatable.
#include <array>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>
#include "config.hpp"

#define PROS_ERR INT32_MAX
#define PROS_ERR_F INFINITY
#define TASK_PRIORITY_MAX 16
#define TASK_PRIORITY_DEFAULT 8
#define TASK_STACK_DEPTH_DEFAULT 0x2000
#define TIMEOUT_MAX 0xffffffffUL

namespace sim {

struct Plant { // one possible robot
        float topSpeed = 72; // in/s
        float lateralTau = 0.12; // seconds to reach 63% of commanded speed
        float turnTau = 0.09;
        float turnRate = 600; // deg/s at full power
        float deadband = 6; // power lost to friction
        float wheelScale = 1.0; // vertical tracking wheel error
        float sideScale = 1.0;
        float imuScale = 1 / config::IMU_SCALE; // reads off by what config.hpp corrects
        float imuDrift = 0; // deg/s
        float distanceNoise = 0.01; // fraction of distance
        int distanceDelayMs = 30;
};

struct World {
        Plant plant;
        double x = 0, y = 0, theta = 0; // true pose, theta radians clockwise from +y
        double speed = 0, spin = 0, slide = 0; // in/s, rad/s, in/s to the right
        double leftPower = 0, rightPower = 0;
        double vertical = 0, horizontal = 0, imuDegrees = 0; // accumulated sensor readings
        std::map<int, std::function<double(double)>> blockers; // by sensor index: true distance -> seen distance
        std::map<int, bool> unplugged; // by port
        std::map<int, bool> buttons; // pressed once
        std::map<int, bool> held; // kept down
        std::map<int, double> motorHeat; // Celsius by port, 25 if not listed
        bool touching = false;

        // Degrees above the bottom stop. Rubber bands rest the lift a little above it.
        double liftAngle = 6, liftSpeed = 0, liftPeak = 0;
        double liftTopSpeed = 120; // degrees per second at full power
        double liftLoad = 10; // degrees per second lost to the weight
        double liftBands = 8; // degrees per second the rubber bands push up near the bottom
        double liftCommand = 0; // degrees per second asked for
        bool liftBraked = false; // holding, not coasting
        std::map<char, bool> pistons; // by 3-wire port, true = extended
        int touchX = 0, touchY = 0, touchCount = 0;
        std::map<std::pair<int, int>, std::string> screen; // text by (x, y)
        bool textLeftScreen = false;
        int stickY = 0, stickX = 0;
        std::array<std::int32_t, 4> millimeters {9999, 9999, 9999, 9999};
        std::minstd_rand random {7};
        std::function<void()> onMillisecond;

        void place(double px, double py, double degrees);
        void step(); // 1 ms
        double rayToWall(int sensor) const;
};

extern World world;
std::uint32_t now();
void sleepUntil(std::uint32_t wake);
int spawn(std::function<void()> body, int priority);
bool finished(int id);
void setPriority(int priority);
int getPriority();
void removeTask(int id);

} // namespace sim

namespace pros {

inline std::uint32_t millis() { return sim::now(); }
inline void delay(std::uint32_t ms) { sim::sleepUntil(sim::now() + ms); }

class Task {
    public:
        template <typename F> explicit Task(F&& f, std::uint32_t priority = 8, std::uint16_t = 0, const char* = "")
            : id(sim::spawn(std::function<void()>(std::forward<F>(f)), priority)) {}
        static Task current() { return Task(); }
        std::uint32_t get_priority() const { return sim::getPriority(); }
        void set_priority(std::uint32_t p) { sim::setPriority(p); }
        void remove() { sim::removeTask(id); }
        static void delay_until(std::uint32_t* previous, std::uint32_t delta) {
            *previous += delta;
            sim::sleepUntil(*previous);
        }
    private:
        Task() = default;
        int id = -1;
};

class Mutex {
    public:
        bool take(std::uint32_t = TIMEOUT_MAX) {
            while (locked) delay(1);
            return locked = true;
        }
        bool give() {
            locked = false;
            return true;
        }
        bool lock() { return take(); }
        void unlock() { give(); }
        bool try_lock() { return locked ? false : locked = true; }
    private:
        bool locked = false;
};

enum class ImuStatus { ready = 0, calibrating = 19, error = 0xFF };
class Imu {
    public:
        explicit Imu(std::uint8_t port) : port(port) {}
        virtual ~Imu() = default;
        virtual std::int32_t reset(bool = false) const { sim::world.imuDegrees = 0; return 1; }
        virtual double get_rotation() const { return dead() ? PROS_ERR_F : sim::world.imuDegrees; }
        virtual double get_heading() const { return dead() ? PROS_ERR_F : std::fmod(std::fmod(sim::world.imuDegrees, 360) + 360, 360); }
        virtual ImuStatus get_status() const { return dead() ? ImuStatus::error : ImuStatus::ready; }
        virtual bool is_calibrating() const { return false; }
    private:
        bool dead() const { return sim::world.unplugged[port]; }
        int port;
};

class Rotation {
    public:
        explicit Rotation(std::int8_t port) : port(port) {}
        virtual ~Rotation() = default;
        virtual std::int32_t get_position() const;
        virtual std::int32_t reset_position() const;
    private:
        int port;
        mutable double zero = 0;
};

class Distance {
    public:
        explicit Distance(std::uint8_t port) : port(port) {}
        std::int32_t get_distance() const;
        std::int32_t get_confidence() const { return get_distance() > 200 ? 63 : 10; }
    private:
        int port;
};

enum class MotorGears { red, green, blue, invalid };
enum class MotorUnits { degrees, rotations, counts };
typedef enum { E_MOTOR_BRAKE_COAST = 0, E_MOTOR_BRAKE_BRAKE = 1, E_MOTOR_BRAKE_HOLD = 2 } motor_brake_mode_e;
typedef motor_brake_mode_e motor_brake_mode_e_t;
enum { E_MOTOR_ENCODER_ROTATIONS };
class MotorGroup {
    public:
        MotorGroup(const std::vector<std::int8_t>& ports, MotorGears gears) : ports(ports), gears(ports.size(), gears) {}
        virtual ~MotorGroup() = default;
        virtual std::int32_t move(std::int32_t power) const;
        virtual std::int32_t brake() const;
        std::int32_t set_brake_mode_all(motor_brake_mode_e) const { return 1; }
        std::int32_t set_gearing(MotorGears gear, std::uint8_t index) { gears[index] = gear; return 1; }
        std::int32_t set_encoder_units_all(int) const { return 1; }
        std::int32_t tare_position_all() const { return 1; }
        std::vector<MotorGears> get_gearing_all() const { return gears; }
        std::vector<double> get_position_all() const { return std::vector<double>(ports.size(), 0); }
        int size() const { return ports.size(); }
        std::vector<double> get_temperature_all() const {
            std::vector<double> all;
            for (const int port : ports) {
                const auto heat = sim::world.motorHeat.find(std::abs(port));
                all.push_back(sim::world.unplugged[std::abs(port)] ? PROS_ERR_F
                              : heat == sim::world.motorHeat.end() ? 25
                                                                  : heat->second);
            }
            return all;
        }
    private:
        std::vector<std::int8_t> ports;
        std::vector<MotorGears> gears;
};

namespace adi {
class Encoder {
    public:
        std::int32_t get_value() const { return 0; }
        std::int32_t reset() const { return 1; }
};
class DigitalOut {
    public:
        DigitalOut(char port, bool extended) : port(port) { sim::world.pistons[port] = extended; }
        std::int32_t set_value(std::int32_t extended) const { sim::world.pistons[port] = extended; return 1; }
    private:
        char port;
};
} // namespace adi

typedef enum { E_CONTROLLER_MASTER } controller_id_e_t;
typedef enum { E_CONTROLLER_ANALOG_LEFT_X, E_CONTROLLER_ANALOG_LEFT_Y, E_CONTROLLER_ANALOG_RIGHT_X } controller_analog_e_t;
typedef enum {
    E_CONTROLLER_DIGITAL_L1, E_CONTROLLER_DIGITAL_L2, E_CONTROLLER_DIGITAL_R1, E_CONTROLLER_DIGITAL_LEFT,
    E_CONTROLLER_DIGITAL_RIGHT, E_CONTROLLER_DIGITAL_X, E_CONTROLLER_DIGITAL_B, E_CONTROLLER_DIGITAL_A
} controller_digital_e_t;
class Controller {
    public:
        explicit Controller(controller_id_e_t) {}
        std::int32_t get_analog(controller_analog_e_t a) { return a == E_CONTROLLER_ANALOG_LEFT_Y ? sim::world.stickY : sim::world.stickX; }
        std::int32_t get_digital_new_press(controller_digital_e_t b) { return std::exchange(sim::world.buttons[b], false); }
        std::int32_t get_digital(controller_digital_e_t b) { return sim::world.held[b]; }
        std::int32_t set_text(int, int, const std::string&) { return 1; }
        std::int32_t rumble(const char*) { return 1; }
};
namespace c {
inline std::int32_t controller_rumble(controller_id_e_t, const char*) { return 1; }
} // namespace c
namespace competition {
inline std::uint8_t get_status() { return 0; }
inline std::uint8_t is_connected() { return 0; }
} // namespace competition
namespace battery {
inline double get_capacity() { return 100; }
} // namespace battery

typedef enum { E_TEXT_MEDIUM } text_format_e_t;
typedef enum { E_TOUCH_RELEASED, E_TOUCH_PRESSED, E_TOUCH_HELD, E_TOUCH_ERROR } last_touch_e_t;
struct screen_touch_status_s_t {
        last_touch_e_t touch_status = E_TOUCH_RELEASED;
        std::int16_t x = 0, y = 0;
        std::int32_t press_count = 0, release_count = 0;
};
namespace screen {
template <typename... A> void print(text_format_e_t, int x, int y, const char* format, A... values) {
    char text[128];
    std::snprintf(text, sizeof text, format, values...);
    if (x < 0 || y < 0 || x + 10 * std::string(text).size() > 480 || y + 20 > 240) sim::world.textLeftScreen = true;
    sim::world.screen[{x, y}] = text;
}
inline void erase() { sim::world.screen.clear(); }
inline void set_pen(std::uint32_t) {}
inline void set_eraser(std::uint32_t) {}
inline void fill_rect(int, int, int, int) {}
inline void draw_line(int, int, int, int) {}
inline screen_touch_status_s_t touch_status() {
    const auto& w = sim::world;
    return {w.touching ? E_TOUCH_PRESSED : E_TOUCH_RELEASED, static_cast<std::int16_t>(w.touchX),
            static_cast<std::int16_t>(w.touchY), w.touchCount, w.touchCount};
}
} // namespace screen

} // namespace pros
