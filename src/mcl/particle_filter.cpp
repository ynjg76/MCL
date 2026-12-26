#include "mcl/particle_filter.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace mcl {

namespace cfg = config::mcl;
constexpr float RAD = static_cast<float>(M_PI) / 180;

const char* toString(Verdict verdict) {
    switch (verdict) {
        case Verdict::USED: return "used";
        case Verdict::NO_READING: return "no reading";
        case Verdict::OUT_OF_RANGE: return "too far";
        case Verdict::BAD_ANGLE: return "bad angle";
        case Verdict::MASKED: return "masked wall";
        case Verdict::OBSTACLE: return "goal in way";
        case Verdict::UNEXPECTED: return "blocked?";
    }
    return "?";
}

WallHit castToWall(Vec2 origin, Vec2 direction) {
    constexpr float HALF_X = config::FIELD_INNER_X / 2;
    constexpr float HALF_Y = config::FIELD_INNER_Y / 2;
    constexpr float FAR = std::numeric_limits<float>::max();
    const float tx = direction.x == 0 ? FAR : ((direction.x > 0 ? HALF_X : -HALF_X) - origin.x) / direction.x;
    const float ty = direction.y == 0 ? FAR : ((direction.y > 0 ? HALF_Y : -HALF_Y) - origin.y) / direction.y;
    if (tx < ty)
        return {tx, direction.x > 0 ? config::Wall::POS_X : config::Wall::NEG_X, origin.y + direction.y * tx,
                std::fabs(direction.x)};
    return {ty, direction.y > 0 ? config::Wall::POS_Y : config::Wall::NEG_Y, origin.x + direction.x * ty,
            std::fabs(direction.y)};
}

static Vec2 beamDirection(const Beam& beam, float theta) {
    return {std::sin(theta + beam.angle), std::cos(theta + beam.angle)};
}

// Lens position relative to the tracking center, in the field frame.
static Vec2 mountInField(const Beam& beam, float theta) {
    const float s = std::sin(theta), c = std::cos(theta);
    return {beam.mount.x * c + beam.mount.y * s, -beam.mount.x * s + beam.mount.y * c};
}

static bool isMasked(const WallHit& hit) {
    return std::any_of(config::WALL_MASKS.begin(), config::WALL_MASKS.end(), [&](const config::WallMask& mask) {
        return mask.wall == hit.wall && std::fabs(hit.along - mask.center) < mask.halfWidth;
    });
}

static bool crossesObstacle(Vec2 origin, Vec2 direction, float length) {
    return std::any_of(config::OBSTACLES.begin(), config::OBSTACLES.end(), [&](const config::Obstacle& o) {
        const float along = std::clamp((o.x - origin.x) * direction.x + (o.y - origin.y) * direction.y, 0.0f, length);
        return std::hypot(origin.x + direction.x * along - o.x, origin.y + direction.y * along - o.y) < o.radius;
    });
}

// Noise grows with distance, and with speed along the beam because the reading's age is uncertain.
static float sensorSigma(float distance, Vec2 direction, Vec2 lag) {
    const float lagAlongBeam = direction.x * lag.x + direction.y * lag.y;
    return std::hypot(cfg::SENSOR_SIGMA_BASE + cfg::SENSOR_SIGMA_SCALE * distance,
                      cfg::LATENCY_UNCERTAINTY * lagAlongBeam);
}

ParticleFilter::ParticleFilter(unsigned seed)
    : particles(cfg::PARTICLES),
      scratch(cfg::PARTICLES),
      random(seed) {
    for (std::size_t i = 0; i < SENSOR_COUNT; i++) {
        const config::DistanceSensorConfig& sensor = config::DISTANCE_SENSORS[i];
        beams[i] = {{sensor.x, sensor.y}, sensor.angleDeg * RAD};
    }
    reset({0, 0}, cfg::START_SIGMA);
}

void ParticleFilter::reset(Vec2 position, float sigma) {
    for (Particle& p : particles)
        p = {position.x + sigma * normal(random), position.y + sigma * normal(random), 1.0f / cfg::PARTICLES};
    computeStatistics();
}

void ParticleFilter::predict(Vec2 delta) {
    const float sigma = cfg::MOTION_NOISE * std::hypot(delta.x, delta.y);
    for (Particle& p : particles) {
        p.x += delta.x + sigma * normal(random);
        p.y += delta.y + sigma * normal(random);
    }
    computeStatistics();
}

SensorReport ParticleFilter::judge(const Beam& beam, float reading, float theta, Vec2 lag) const {
    const Vec2 direction = beamDirection(beam, theta);
    const Vec2 offset = mountInField(beam, theta);
    const Vec2 origin {mean.x + offset.x - lag.x, mean.y + offset.y - lag.y};
    const WallHit hit = castToWall(origin, direction);

    const auto report = [&](Verdict verdict) { return SensorReport {hit.distance, verdict}; };
    if (hit.distance > cfg::MAX_WALL_DISTANCE || hit.distance < cfg::MIN_READING) return report(Verdict::OUT_OF_RANGE);
    if (!std::isfinite(reading)) return report(Verdict::NO_READING);
    if (hit.cosIncidence < std::cos(cfg::MAX_INCIDENCE_DEG * RAD)) return report(Verdict::BAD_ANGLE);
    if (isMasked(hit)) return report(Verdict::MASKED);
    if (crossesObstacle(origin, direction, hit.distance)) return report(Verdict::OBSTACLE);

    // Allow for both sensor noise and how unsure the filter currently is along this beam.
    const float positionSigma = std::hypot(direction.x * spread.x, direction.y * spread.y);
    const float gate =
        std::min(cfg::MAX_GATE, cfg::GATE_SIGMAS * std::hypot(sensorSigma(hit.distance, direction, lag), positionSigma));
    return report(std::fabs(reading - hit.distance) > gate ? Verdict::UNEXPECTED : Verdict::USED);
}

void ParticleFilter::update(const Readings& readings, float theta, Vec2 lag) {
    bool anyUsed = false;
    for (std::size_t i = 0; i < SENSOR_COUNT; i++) {
        reports[i] = judge(beams[i], readings[i], theta, lag);
        anyUsed = anyUsed || reports[i].verdict == Verdict::USED;
    }
    if (!anyUsed) return;

    float total = 0;
    for (std::size_t i = 0; i < SENSOR_COUNT; i++) {
        if (reports[i].verdict != Verdict::USED) continue;
        const Vec2 direction = beamDirection(beams[i], theta);
        const Vec2 offset = mountInField(beams[i], theta);
        const float sigma = sensorSigma(reports[i].expected, direction, lag);
        for (Particle& p : particles) {
            const WallHit hit = castToWall({p.x + offset.x - lag.x, p.y + offset.y - lag.y}, direction);
            const float z = (readings[i] - hit.distance) / sigma;
            // the 0.02 floor keeps one bad reading from wiping out every particle
            p.weight *= std::pow(0.02f + 0.98f * std::exp(-0.5f * z * z), cfg::LIKELIHOOD_POWER);
        }
    }
    for (const Particle& p : particles) total += p.weight;
    if (!(total > 0) || !std::isfinite(total)) {
        for (Particle& p : particles) p.weight = 1.0f / cfg::PARTICLES;
        return;
    }
    float sumSquares = 0;
    for (Particle& p : particles) {
        p.weight /= total;
        sumSquares += p.weight * p.weight;
    }
    computeStatistics();
    if (1 / sumSquares < cfg::PARTICLES / 2.0f) resample();
}

void ParticleFilter::computeStatistics() {
    Vec2 sum;
    for (const Particle& p : particles) {
        sum.x += p.weight * p.x;
        sum.y += p.weight * p.y;
    }
    Vec2 variance;
    for (const Particle& p : particles) {
        variance.x += p.weight * (p.x - sum.x) * (p.x - sum.x);
        variance.y += p.weight * (p.y - sum.y) * (p.y - sum.y);
    }
    mean = sum;
    spread = {std::sqrt(variance.x), std::sqrt(variance.y)};
}

// Low-variance resampling: one random offset, then evenly spaced picks.
void ParticleFilter::resample() {
    constexpr float STEP = 1.0f / cfg::PARTICLES;
    float pick = std::uniform_real_distribution<float>(0, STEP)(random);
    float cumulative = particles[0].weight;
    std::size_t source = 0;
    for (Particle& out : scratch) {
        while (pick > cumulative && source + 1 < particles.size()) cumulative += particles[++source].weight;
        out = {particles[source].x + cfg::RESAMPLE_JITTER * normal(random),
               particles[source].y + cfg::RESAMPLE_JITTER * normal(random), STEP};
        pick += STEP;
    }
    particles.swap(scratch);
}

Vec2 correctionStep(Vec2 estimate, Vec2 spread, Vec2 odometry) {
    const auto axis = [](float target, float sigma, float current) {
        if (!(sigma < cfg::MAX_SPREAD)) return 0.0f;
        return std::clamp(cfg::CORRECTION_GAIN * (target - current), -cfg::MAX_CORRECTION_STEP,
                          cfg::MAX_CORRECTION_STEP);
    };
    return {axis(estimate.x, spread.x, odometry.x), axis(estimate.y, spread.y, odometry.y)};
}

} // namespace mcl
