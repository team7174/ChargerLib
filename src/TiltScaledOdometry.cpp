#include "chargerlib/swerve/TiltScaledOdometry.hpp"
#include <cmath>

namespace chargerlib {
using namespace wpi::units;
std::optional<wpi::math::SwerveModulePosition> TiltScaledOdometry::ProjectDelta(
    Wheel delta, radian_t pitch, radian_t roll) {
    if (!std::isfinite(delta.distance.value()) || !std::isfinite(delta.angle.Cos()) ||
        !std::isfinite(delta.angle.Sin()) || !std::isfinite(pitch.value()) ||
        !std::isfinite(roll.value())) return std::nullopt;
    if (pitch.value() == 0 && roll.value() == 0) return delta;
    const double x = delta.angle.Cos() * std::cos(pitch.value());
    const double y = delta.angle.Sin() * std::cos(roll.value());
    delta.distance *= std::hypot(x, y);
    if (!std::isfinite(delta.distance.value())) return std::nullopt;
    delta.angle = wpi::math::Rotation2d{radian_t{std::atan2(y, x)}};
    return delta;
}

std::optional<wpi::math::SwerveModulePosition> TiltScaledOdometry::Update(
    Wheel raw, radian_t pitch, radian_t roll) {
    auto delta = raw;
    delta.distance -= previous.value_or(raw.distance);
    auto result = ProjectDelta(delta, pitch, roll);
    if (result) {
        if (!previous || (corrected == *previous && pitch.value() == 0 && roll.value() == 0))
            result->distance = raw.distance;
        else result->distance += corrected;
        if (std::isfinite(result->distance.value())) {
            previous = raw.distance;
            corrected = result->distance;
            return result;
        }
    }
    Reset();
    return std::nullopt;
}
}  // namespace chargerlib