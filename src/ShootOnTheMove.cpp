#include "chargerlib/core/ShootOnTheMove.hpp"
#include <cmath>

namespace chargerlib {
using namespace wpi::units;
ShootSolution ShootOnTheMove::Solve(const wpi::math::Pose2d& robot,
    meters_per_second_t vx, meters_per_second_t vy, wpi::math::Translation2d target,
    const std::function<second_t(meter_t)>& flight, meters_per_second_squared_t ax,
    meters_per_second_squared_t ay, second_t latency) {
    if (!flight || latency.value() < 0 || !std::isfinite(robot.Rotation().Cos()) ||
        !std::isfinite(robot.Rotation().Sin())) return {};
    const auto ux = vx + ax * latency, uy = vy + ay * latency;
    const auto x = robot.X() + (vx + ux) * latency * 0.5;
    const auto y = robot.Y() + (vy + uy) * latency * 0.5;
    second_t t{};
    for (int i = 0; i < 10; ++i) {
        const auto tx = target.X() - ux * t, ty = target.Y() - uy * t;
        const double dx = (tx - x).value(), dy = (ty - y).value();
        const meter_t range{std::hypot(dx, dy)};
        if (!std::isfinite(range.value())) return {};
        const auto next = flight(range);
        if (!std::isfinite(next.value()) || next.value() < 0) return {};
        if (std::abs((next - t).value()) <= 1e-6 &&
            std::abs((next - t).value()) * std::hypot(ux.value(), uy.value()) <= 1e-5) {
            return {wpi::math::Translation2d{tx, ty}, wpi::math::Rotation2d{radian_t{std::atan2(dy, dx)}},
                    range, next, true};
        }
        t = next;
    }
    return {};
}
}  // namespace chargerlib