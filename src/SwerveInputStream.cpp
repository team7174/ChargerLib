#include "chargerlib/core/SwerveInputStream.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace chargerlib {
namespace {
bool Valid(double v) { return std::isfinite(v) && v >= 0; }
double Wrap(double angle) { return std::remainder(angle, 2 * std::numbers::pi); }
}
SwerveInputStream& SwerveInputStream::Deadband(double value) {
    if (!Valid(value) || value >= 1) throw std::invalid_argument{"Invalid deadband"};
    deadband = value;
    return *this;
}
SwerveInputStream& SwerveInputStream::Exponent(double value) {
    if (!Valid(value) || value < 1) throw std::invalid_argument{"Invalid exponent"};
    exponent = value;
    return *this;
}
SwerveInputStream& SwerveInputStream::Scale(wpi::units::meters_per_second_t translation,
                                            wpi::units::radians_per_second_t rotation) {
    if (!Valid(translation.value()) || !Valid(rotation.value())) throw std::invalid_argument{"Invalid scale"};
    speed = translation.value();
    rate = rotation.value();
    return *this;
}
SwerveInputStream& SwerveInputStream::CollisionThreshold(double value) {
    if (!Valid(value)) throw std::invalid_argument{"Invalid jerk limit"};
    threshold = value;
    return *this;
}
SwerveInputStream& SwerveInputStream::HeadingLock(double p, double i, double d, wpi::units::radian_t iZone) {
    if (!Valid(p) || !Valid(i) || !Valid(d) || !Valid(iZone.value())) throw std::invalid_argument{"Invalid PID"};
    kp = p; ki = i; kd = d; zone = iZone.value(); lock = true;
    return *this;
}
SwerveInputStream& SwerveInputStream::AimAt(std::optional<wpi::math::Translation2d> point,
                                            wpi::units::second_t flightTime) {
    if (!Valid(flightTime.value()) || (point && (!std::isfinite(point->X().value()) ||
        !std::isfinite(point->Y().value())))) throw std::invalid_argument{"Invalid aim"};
    if (target != point) { heading.reset(); previousError.reset(); integral = 0; }
    target = point;
    flight = flightTime.value();
    return *this;
}
void SwerveInputStream::Reset() {
    heading.reset(); previousError.reset(); previous.reset(); ax.reset(); ay.reset();
    integral = 0; collision = false;
}
SwerveInputStream::Velocity SwerveInputStream::Evaluate(double x, double y, double turn,
    const wpi::math::Pose2d& pose, Velocity measured, wpi::units::second_t dt) {
    using namespace wpi::units;
    const double t = dt.value(), yaw = pose.Rotation().Radians().value();
    if (!Valid(t) || t == 0 || !std::isfinite(std::hypot(x, y)) || !std::isfinite(turn) ||
        !std::isfinite(yaw) || !std::isfinite(pose.X().value()) || !std::isfinite(pose.Y().value()) ||
        !std::isfinite(measured.vx.value()) || !std::isfinite(measured.vy.value())) {
        Reset(); return {};
    }
    collision = false;
    if (previous) {
        const double nx = (measured.vx - previous->vx).value() / t;
        const double ny = (measured.vy - previous->vy).value() / t;
        if (ax) collision = std::hypot(nx - *ax, ny - *ay) / t > threshold;
        ax = nx; ay = ny;
    }
    previous = measured;
    const auto shape = [&](double a) {
        return std::pow(std::clamp((a - deadband) / (1 - deadband), 0.0, 1.0), exponent);
    };
    const double magnitude = std::hypot(x, y);
    const double scale = magnitude > 0 ? shape(magnitude) * (flipped ? -speed : speed) / magnitude : 0;
    double omega = std::copysign(shape(std::abs(turn)) * rate, turn);
    if (target || (lock && omega == 0)) {
        if (!heading) heading = yaw;
        if (target) {
            const double dx = (target->X() - pose.X()).value() - measured.vx.value() * flight;
            const double dy = (target->Y() - pose.Y()).value() - measured.vy.value() * flight;
            heading = dx == 0 && dy == 0 ? yaw : std::atan2(dy, dx);
        }
        const double error = Wrap(*heading - yaw);
        integral = ki > 0 && std::abs(error) <= zone ?
            std::clamp(integral + error * t, -rate / ki, rate / ki) : 0;
        const double derivative = previousError ? Wrap(error - *previousError) / t : 0;
        previousError = error;
        omega = std::clamp(kp * error + ki * integral + kd * derivative, -rate, rate);
    } else {
        heading.reset(); previousError.reset(); integral = 0;
    }
    return {meters_per_second_t{x * scale}, meters_per_second_t{y * scale}, radians_per_second_t{omega}};
}
}