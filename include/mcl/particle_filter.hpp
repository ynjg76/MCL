#pragma once
#include <array>
#include <random>
#include <vector>
#include "config.hpp"

// The localization math, free of PROS so tests/ can run it on a computer.
//
// Only x and y are estimated. Heading comes from the inertial sensor, which is far more
// precise than anything four distance sensors could work out.
namespace mcl {

struct Vec2 {
        float x = 0, y = 0;
};

// What happened to a sensor's latest reading. Shown on the sensor test screen.
enum class Verdict { USED, NO_READING, OUT_OF_RANGE, BAD_ANGLE, MASKED, OBSTACLE, UNEXPECTED };

const char* toString(Verdict verdict);

struct WallHit {
        float distance;
        config::Wall wall;
        float along; // where on the wall it landed
        float cosIncidence; // 1 = straight on
};

// Distance from a point inside the field to the first wall in direction (dx, dy).
WallHit castToWall(Vec2 origin, Vec2 direction);

struct Beam {
        Vec2 mount; // robot frame, right/forward
        float angle; // radians, clockwise from forward
};

constexpr std::size_t SENSOR_COUNT = config::DISTANCE_SENSORS.size();
using Readings = std::array<float, SENSOR_COUNT>; // inches, NaN = nothing seen

struct SensorReport {
        float expected = 0;
        Verdict verdict = Verdict::NO_READING;
};

class ParticleFilter {
    public:
        explicit ParticleFilter(unsigned seed = 1);

        void reset(Vec2 position, float sigma);

        // Moves every particle by the odometry displacement (field frame) plus noise.
        void predict(Vec2 delta);

        // Weighs particles against the walls.
        // theta: heading in radians. lag: field-frame distance moved since the readings were taken.
        void update(const Readings& readings, float theta, Vec2 lag);

        Vec2 getEstimate() const { return mean; }

        // Standard deviation of the particles on each axis: how unsure the filter is.
        Vec2 getSpread() const { return spread; }

        const std::array<SensorReport, SENSOR_COUNT>& getReports() const { return reports; }
    private:
        struct Particle {
                float x, y, weight;
        };

        SensorReport judge(const Beam& beam, float reading, float theta, Vec2 lag) const;
        void computeStatistics();
        void resample();

        std::vector<Particle> particles;
        std::vector<Particle> scratch;
        std::array<Beam, SENSOR_COUNT> beams;
        std::array<SensorReport, SENSOR_COUNT> reports {};
        Vec2 mean, spread;
        std::minstd_rand random;
        std::normal_distribution<float> normal {0, 1};
};

// How far to nudge odometry toward the estimate this cycle. Each axis moves only if the
// filter is confident about it, and never by more than MAX_CORRECTION_STEP.
Vec2 correctionStep(Vec2 estimate, Vec2 spread, Vec2 odometry);

} // namespace mcl
