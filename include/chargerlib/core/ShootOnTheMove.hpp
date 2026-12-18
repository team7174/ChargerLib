#pragma once
#include <functional>
#include "wpi/math/geometry/Pose2d.hpp"
#include "wpi/units/acceleration.hpp"
#include "wpi/units/velocity.hpp"
#include "wpi/units/time.hpp"

namespace chargerlib {
/// Field aim from the predicted release pose. Never fire unless converged.
struct ShootSolution {
    wpi::math::Translation2d virtualTarget;
    wpi::math::Rotation2d aimHeading;
    wpi::units::meter_t effectiveDistance{};
    wpi::units::second_t flightTime{};
    bool converged = false;
};

/// Predict release under constant field acceleration, then inherit release velocity only.
class ShootOnTheMove {
public:
    /// Iterate at most ten times; empty, negative or nonfinite flight estimates fail closed.
    static ShootSolution Solve(const wpi::math::Pose2d& robot,
        wpi::units::meters_per_second_t vx, wpi::units::meters_per_second_t vy,
        wpi::math::Translation2d target,
        const std::function<wpi::units::second_t(wpi::units::meter_t)>& flight,
        wpi::units::meters_per_second_squared_t ax = {},
        wpi::units::meters_per_second_squared_t ay = {}, wpi::units::second_t latency = {});
};
}  // namespace chargerlib