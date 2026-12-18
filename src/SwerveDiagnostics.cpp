#include "chargerlib/swerve/SwerveDiagnostics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include "chargerlib/core/UnitMetadata.hpp"
#include "wpi/nt/BooleanTopic.hpp"
#include "wpi/nt/DoubleTopic.hpp"

namespace chargerlib {
using namespace wpi::units;

SwerveSkidDetector::SwerveSkidDetector(std::array<wpi::math::Translation2d, 4> offsets,
        double threshold, meters_per_second_t deadband)
    : locations{offsets}, limit{threshold}, minimumSpeed{deadband} {
    if (!std::isfinite(limit) || limit < 1 || !std::isfinite(deadband.value()) || deadband.value() < 0)
        throw std::invalid_argument{"Invalid skid detection limits"};
    for (const auto& location : locations) {
        if (!std::isfinite(location.X().value()) || !std::isfinite(location.Y().value()))
            throw std::invalid_argument{"Invalid module offset"};
    }
}

SkidResult SwerveSkidDetector::Update(const std::array<wpi::math::SwerveModuleVelocity, 4>& modules,
                                     radians_per_second_t omega) const {
    double slowest = std::numeric_limits<double>::max(), fastest = 0;
    for (std::size_t i = 0; i < modules.size(); ++i) {
        const auto& wheel = modules[i];
        const double x = wheel.velocity.value() * wheel.angle.Cos() + omega.value() * locations[i].Y().value();
        const double y = wheel.velocity.value() * wheel.angle.Sin() - omega.value() * locations[i].X().value();
        const double speed = std::hypot(x, y);
        if (!std::isfinite(speed)) return {};
        slowest = std::min(slowest, speed);
        fastest = std::max(fastest, speed);
    }
    if (fastest <= minimumSpeed.value()) return {};
    // A stationary wheel while others move is maximal slip, not a stationary robot.
    const double maximum = std::numeric_limits<double>::max();
    const double ratio = slowest == 0 ? maximum : std::min(maximum, fastest / slowest);
    return {ratio, ratio > limit};
}

CollisionDetector::CollisionDetector(HorizontalJerk threshold, second_t hold)
    : limit{threshold}, duration{hold} {
    if (!std::isfinite(limit.value()) || limit.value() <= 0 || !std::isfinite(hold.value()) || hold.value() < 0)
        throw std::invalid_argument{"Invalid collision detection limits"};
}

void CollisionDetector::Reset() {
    seeded = false;
    remaining = {};
}

CollisionResult CollisionDetector::Update(meters_per_second_squared_t ax, meters_per_second_squared_t ay,
                                           second_t dt) {
    if (!std::isfinite(dt.value()) || dt.value() <= 0 || !std::isfinite(ax.value()) || !std::isfinite(ay.value())) {
        Reset();
        return {};
    }
    const HorizontalJerk jerk{seeded ? std::hypot((ax - previousX).value(), (ay - previousY).value()) / dt.value() : 0};
    if (!std::isfinite(jerk.value())) {
        Reset();
        return {};
    }
    previousX = ax;
    previousY = ay;
    seeded = true;
    const bool impact = jerk > limit;
    remaining = impact ? duration : std::max(second_t{}, remaining - dt);
    return {ax, ay, jerk, impact || remaining > second_t{}};
}

struct SwerveDiagnosticsLogger::Entries {
    wpi::log::DataLog& log;
    wpi::nt::NetworkTableInstance nt;
    struct Number {
        wpi::log::DoubleLogEntry entry;
        wpi::nt::DoublePublisher publisher;
        ~Number() { entry = {}; }
        void Write(double value) { entry.Append(value); publisher.Set(value); }
    };
    Number Metric(std::string_view path, std::string_view unit) {
        return {{log, path, UnitMetadata::Json(unit)}, UnitMetadata::Publish(nt.GetDoubleTopic(path), unit)};
    }
    Number ratio = Metric("/ChargerLib/Swerve/SkidRatio", "ratio");
    Number ax = Metric("/ChargerLib/Swerve/Ax", "m/s^2"), ay = Metric("/ChargerLib/Swerve/Ay", "m/s^2");
    Number jerk = Metric("/ChargerLib/Swerve/Jerk", "m/s^3");
    static constexpr auto skidPath = "/ChargerLib/Swerve/IsSkidding";
    static constexpr auto collisionPath = "/ChargerLib/Swerve/CollisionDetected";
    wpi::log::BooleanLogEntry skid{log, skidPath}, collision{log, collisionPath};
    wpi::nt::BooleanPublisher skidPublisher = nt.GetBooleanTopic(skidPath).Publish();
    wpi::nt::BooleanPublisher collisionPublisher = nt.GetBooleanTopic(collisionPath).Publish();
    Entries(wpi::log::DataLog& sink, wpi::nt::NetworkTableInstance instance) : log{sink}, nt{instance} {}
    ~Entries() { skid = {}; collision = {}; }
};

SwerveDiagnosticsLogger::SwerveDiagnosticsLogger(wpi::log::DataLog& log, wpi::nt::NetworkTableInstance nt)
    : entries{std::make_unique<Entries>(log, nt)} {}
SwerveDiagnosticsLogger::~SwerveDiagnosticsLogger() = default;

void SwerveDiagnosticsLogger::Log(const SkidResult& sample) {
    entries->ratio.Write(sample.skidRatio);
    entries->skid.Append(sample.isSkidding);
    entries->skidPublisher.Set(sample.isSkidding);
}

void SwerveDiagnosticsLogger::Log(const CollisionResult& sample) {
    entries->ax.Write(sample.ax.value());
    entries->ay.Write(sample.ay.value());
    entries->jerk.Write(sample.jerk.value());
    entries->collision.Append(sample.collisionDetected);
    entries->collisionPublisher.Set(sample.collisionDetected);
}
}  // namespace chargerlib