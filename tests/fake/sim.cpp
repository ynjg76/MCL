#include "sim.hpp"
#include "config.hpp"

namespace sim {

World world;

// ---------------------------------------------------------------- scheduler
struct TaskState {
        std::uint32_t wake = 0;
        int priority = 8;
        bool done = false;
};

static std::mutex gate;
static std::condition_variable changed;
static std::vector<std::unique_ptr<TaskState>> tasks = [] {
    std::vector<std::unique_ptr<TaskState>> t;
    t.push_back(std::make_unique<TaskState>()); // the main thread
    return t;
}();
static int running = 0;
static thread_local int self = 0;
static std::uint32_t clockMs = 0;

std::uint32_t now() { return clockMs; }

static void switchTasks(std::unique_lock<std::mutex>& lock, bool exiting) {
    int next = -1;
    for (int i = 0; i < static_cast<int>(tasks.size()); i++) {
        if (tasks[i]->done) continue;
        if (next < 0 || tasks[i]->wake < tasks[next]->wake ||
            (tasks[i]->wake == tasks[next]->wake && tasks[i]->priority > tasks[next]->priority))
            next = i;
    }
    while (clockMs < tasks[next]->wake) {
        clockMs++;
        world.step();
    }
    running = next;
    changed.notify_all();
    if (!exiting) changed.wait(lock, [] { return running == self; });
}

void sleepUntil(std::uint32_t wake) {
    std::unique_lock lock(gate);
    tasks[self]->wake = std::max(wake, clockMs);
    switchTasks(lock, false);
}

int spawn(std::function<void()> body, int priority) {
    std::unique_lock lock(gate);
    const int id = tasks.size();
    tasks.push_back(std::make_unique<TaskState>());
    tasks[id]->wake = clockMs;
    tasks[id]->priority = priority;
    std::thread([id, body = std::move(body)] {
        self = id;
        {
            std::unique_lock inner(gate);
            changed.wait(inner, [] { return running == self; });
        }
        body();
        std::unique_lock inner(gate);
        tasks[id]->done = true;
        switchTasks(inner, true);
    }).detach();
    return id;
}

bool finished(int id) { return tasks[id]->done; }
void removeTask(int id) { tasks[id]->done = true; }
void setPriority(int priority) { tasks[self]->priority = priority; }
int getPriority() { return tasks[self]->priority; }

// ------------------------------------------------------------------ physics
void World::place(double px, double py, double degrees) {
    x = px, y = py, theta = degrees * M_PI / 180;
    speed = spin = slide = 0;
}

double World::rayToWall(int i) const {
    const auto& s = config::DISTANCE_SENSORS[i];
    const double c = std::cos(theta), n = std::sin(theta);
    const double ox = x + s.x * c + s.y * n, oy = y - s.x * n + s.y * c;
    const double a = theta + s.angleDeg * M_PI / 180, dx = std::sin(a), dy = std::cos(a);
    const double hx = config::FIELD_INNER_X / 2, hy = config::FIELD_INNER_Y / 2;
    const double tx = std::fabs(dx) < 1e-9 ? 1e9 : ((dx > 0 ? hx : -hx) - ox) / dx;
    const double ty = std::fabs(dy) < 1e-9 ? 1e9 : ((dy > 0 ? hy : -hy) - oy) / dy;
    return std::min(tx, ty);
}

void World::step() {
    constexpr double DT = 0.001;
    const auto effective = [&](double p) {
        const double usable = std::max(0.0, std::fabs(p) - plant.deadband) / (127 - plant.deadband);
        return std::copysign(usable, p);
    };
    const double l = effective(leftPower), r = effective(rightPower);
    speed += ((l + r) / 2 * plant.topSpeed - speed) * DT / plant.lateralTau;
    spin += ((l - r) / 2 * plant.turnRate * M_PI / 180 - spin) * DT / plant.turnTau;

    const double bands = liftAngle < 6 && !liftBraked ? liftBands : 0;
    liftSpeed += (liftCommand + bands - liftSpeed) * DT / (liftBraked ? 0.03 : 0.08);
    liftAngle += liftSpeed * DT;
    if (liftAngle < 0) liftAngle = liftSpeed = 0;
    liftPeak = std::fmax(liftPeak, liftAngle);

    const double middle = theta + spin * DT / 2;
    x += (speed * std::sin(middle) + slide * std::cos(middle)) * DT;
    y += (speed * std::cos(middle) - slide * std::sin(middle)) * DT;
    theta += spin * DT;
    imuDegrees += (spin * 180 / M_PI * plant.imuScale + plant.imuDrift) * DT;
    // A wheel right of center moves backward in a clockwise turn; one in front moves right.
    vertical += (speed - spin * config::VERTICAL_WHEEL_OFFSET) * plant.wheelScale * DT;
    horizontal += (slide + spin * config::HORIZONTAL_WHEEL_OFFSET) * plant.sideScale * DT;

    if (clockMs % 33 == 0) { // sensors refresh about 30 times a second, delayed
        static std::array<std::vector<std::int32_t>, 4> queue;
        for (int i = 0; i < 4; i++) {
            double d = rayToWall(i);
            if (blockers.count(i)) d = blockers[i](d);
            d *= 1 + plant.distanceNoise * std::normal_distribution<double>()(random);
            queue[i].push_back(d * 25.4 > 2000 || d < 0 ? 9999 : std::lround(d * 25.4));
            const std::size_t behind = plant.distanceDelayMs / 33;
            millimeters[i] = queue[i][queue[i].size() > behind ? queue[i].size() - 1 - behind : 0];
        }
    }
    if (onMillisecond) onMillisecond();
}

} // namespace sim

namespace pros {

static double centidegrees(int port) {
    if (std::abs(port) == std::abs(config::lift::ROTATION_PORT)) return (sim::world.liftAngle + 37) * 100;
    const bool isVertical = std::abs(port) == std::abs(config::VERTICAL_ROTATION_PORT);
    const double inches = isVertical ? sim::world.vertical : sim::world.horizontal;
    return inches / (M_PI * (isVertical ? config::VERTICAL_WHEEL_DIAMETER : config::HORIZONTAL_WHEEL_DIAMETER)) * 36000;
}

std::int32_t Rotation::get_position() const {
    return sim::world.unplugged[std::abs(port)] ? PROS_ERR : std::lround(centidegrees(port) - zero);
}

std::int32_t Rotation::reset_position() const {
    zero = centidegrees(port);
    return 1;
}

std::int32_t Distance::get_distance() const {
    if (sim::world.unplugged[port]) return PROS_ERR;
    for (std::size_t i = 0; i < config::DISTANCE_SENSORS.size(); i++)
        if (config::DISTANCE_SENSORS[i].port == port) return sim::world.millimeters[i];
    return PROS_ERR;
}

static bool isLift(const std::vector<std::int8_t>& ports) { return ports[0] == config::lift::PORTS[0]; }

std::int32_t MotorGroup::brake() const {
    MotorGroup::move(0);
    if (isLift(ports)) sim::world.liftBraked = true;
    return 1;
}

std::int32_t MotorGroup::move(std::int32_t power) const {
    const double p = std::fmin(127, std::fmax(-127, power));
    if (isLift(ports)) {
        sim::world.liftCommand = p / 127 * sim::world.liftTopSpeed - (power == 0 ? 0 : sim::world.liftLoad);
        sim::world.liftBraked = false;
    }
    if (ports[0] == config::LEFT_DRIVE_PORTS[0]) sim::world.leftPower = p;
    if (ports[0] == config::RIGHT_DRIVE_PORTS[0]) sim::world.rightPower = p;
    return 1;
}

} // namespace pros
