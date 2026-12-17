#pragma once
#include <optional>
#include "wpi/math/geometry/Pose2d.hpp"
#include "wpi/math/kinematics/ChassisVelocities.hpp"

namespace chargerlib {
// Field-relative measured and commanded velocities. Evaluate once per loop.
class SwerveInputStream {
public:
    using Velocity = wpi::math::ChassisVelocities;
    SwerveInputStream& Deadband(double value);
    SwerveInputStream& Exponent(double value);
    SwerveInputStream& Scale(wpi::units::meters_per_second_t translation,
                             wpi::units::radians_per_second_t rotation);
    SwerveInputStream& AllianceFlip(bool flip) { flipped = flip; return *this; }
    SwerveInputStream& HeadingLock(double p, double i, double d, wpi::units::radian_t iZone);
    SwerveInputStream& AimAt(std::optional<wpi::math::Translation2d> target,
                             wpi::units::second_t flightTime = {});
    SwerveInputStream& CollisionThreshold(double metersPerSecondCubed);
    Velocity Evaluate(double x, double y, double turn, const wpi::math::Pose2d& pose,
                      Velocity measured, wpi::units::second_t dt);
    bool Collision() const { return collision; }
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