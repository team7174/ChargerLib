#pragma once
#include <optional>
#include "wpi/math/geometry/Pose2d.hpp"
#include "wpi/math/kinematics/ChassisVelocities.hpp"

namespace chargerlib {
// Field-relative measured and commanded velocities. Evaluate once per loop.
/// Stateful field-relative driver assist. Use one stream per drive loop.
class SwerveInputStream {
public:
    /// Field-relative chassis motion in m/s and rad/s.
    using Velocity = wpi::math::ChassisVelocities;
    /// Set the normalized stick deadband; avoid filtering twice.
    SwerveInputStream& Deadband(double value);
    /// Set the response curve exponent for stick shaping.
    SwerveInputStream& Exponent(double value);
    /// Set full-scale translation in m/s and rotation in rad/s.
    SwerveInputStream& Scale(wpi::units::meters_per_second_t translation,
                             wpi::units::radians_per_second_t rotation);
    /// Reverse translation for the opposite alliance without reversing rotation.
    SwerveInputStream& AllianceFlip(bool flip) { flipped = flip; return *this; }
    /// Configure heading PID and integral zone in radians; manual rotation releases lock.
    SwerveInputStream& HeadingLock(double p, double i, double d, wpi::units::radian_t iZone);
    /// Prioritize a field target with flight-time compensation; nullopt cancels aiming.
    SwerveInputStream& AimAt(std::optional<wpi::math::Translation2d> target,
                             wpi::units::second_t flightTime = {});
    /// Set the translational jerk threshold in m/s cubed.
    SwerveInputStream& CollisionThreshold(double metersPerSecondCubed);
    /// Evaluate once per cycle with normalized sticks, field-relative feedback and elapsed
    /// seconds.
    Velocity Evaluate(double x, double y, double turn, const wpi::math::Pose2d& pose,
                      Velocity measured, wpi::units::second_t dt);
    /// Report the last cycle jerk heuristic, not confirmed contact.
    bool Collision() const { return collision; }
    /// Clear motion history on disable.
    void Reset();
private:
    double deadband = 0, exponent = 1, speed = 1, rate = 1, threshold = 100;
    bool flipped = false, lock = false, collision = false;
    double kp = 4, ki = 0, kd = 0, zone = 0, integral = 0, flight = 0;
    std::optional<double> heading, previousError;
    std::optional<wpi::math::Translation2d> target;
    std::optional<Velocity> previous;
    std::optional<double> ax, ay;
};
}