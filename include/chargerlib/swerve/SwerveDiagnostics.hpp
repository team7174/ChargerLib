#pragma once

#include <array>
#include <memory>
#include "wpi/datalog/DataLog.hpp"
#include "wpi/math/geometry/Translation2d.hpp"
#include "wpi/math/kinematics/SwerveModuleVelocity.hpp"
#include "wpi/nt/NetworkTableInstance.hpp"
#include "wpi/system/DataLogManager.hpp"
#include "wpi/units/acceleration.hpp"
#include "wpi/units/angular_velocity.hpp"

namespace chargerlib {
/// Rotation-compensated wheel speed spread; invalid or stationary samples are neutral.
struct SkidResult {
    double skidRatio = 1;
    bool isSkidding = false;
};

/// Compare four measured module velocities in robot coordinates.
class SwerveSkidDetector {
public:
    /// Supply offsets from the center of rotation in measurement order.
    explicit SwerveSkidDetector(std::array<wpi::math::Translation2d, 4> offsets,
        double threshold = 1.2, wpi::units::meters_per_second_t deadband = wpi::units::meters_per_second_t{0.1});
    /// Remove omega cross radius before comparing fastest and slowest wheels.
    SkidResult Update(const std::array<wpi::math::SwerveModuleVelocity, 4>& modules,
                      wpi::units::radians_per_second_t omega) const;
private:
    std::array<wpi::math::Translation2d, 4> locations;
    double limit;
    wpi::units::meters_per_second_t minimumSpeed;
};

using HorizontalJerk = decltype(wpi::units::meters_per_second_squared_t{} / wpi::units::second_t{});

/// Horizontal acceleration, jerk magnitude and held impact indication.
struct CollisionResult {
    wpi::units::meters_per_second_squared_t ax{}, ay{};
    HorizontalJerk jerk{};
    bool collisionDetected = false;
};

/// Detect abrupt changes in horizontal acceleration without differentiating across gaps.
class CollisionDetector {
public:
    /// Set the jerk threshold in m/s cubed and optional retriggerable hold time.
    explicit CollisionDetector(HorizontalJerk threshold, wpi::units::second_t hold = {});
    /// Sample both axes together; invalid inputs reset history and hold.
    CollisionResult Update(wpi::units::meters_per_second_squared_t ax,
                           wpi::units::meters_per_second_squared_t ay, wpi::units::second_t dt);
    /// Clear history when disabling or resetting the IMU.
    void Reset();
private:
    HorizontalJerk limit;
    wpi::units::second_t duration, remaining{};
    wpi::units::meters_per_second_squared_t previousX{}, previousY{};
    bool seeded = false;
};

/// Persistent scalar NT4 and WPILOG publishers under /ChargerLib/Swerve.
class SwerveDiagnosticsLogger {
public:
    /// Bind sinks that outlive this logger.
    explicit SwerveDiagnosticsLogger(wpi::log::DataLog& log = wpi::DataLogManager::GetLog(),
        wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::GetDefault());
    /// Release all diagnostic registrations.
    ~SwerveDiagnosticsLogger();
    /// Record a rotation-compensated speed ratio and skid flag.
    void Log(const SkidResult& sample);
    /// Record horizontal acceleration, jerk and the held collision flag.
    void Log(const CollisionResult& sample);
private:
    struct Entries;
    std::unique_ptr<Entries> entries;
};
}  // namespace chargerlib