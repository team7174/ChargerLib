#include "chargerlib/mechanisms/DoubleJointedArm.hpp"
#include "MotorPair.hpp"

namespace chargerlib {
using namespace wpi::units;
namespace {
// Prefer the principal angle, then an equivalent winding within travel.
std::optional<turn_t> Fit(double radians, const AxisControl& axis) {
    double t = turn_t{radian_t{radians}}.value();
    const double lo = axis.minimum.value(), hi = axis.maximum.value();
    constexpr double epsilon = 1e-12;
    if (!std::isfinite(t)) return std::nullopt;
    if (t < lo - epsilon) t += std::ceil(lo - t - epsilon);
    else if (t > hi + epsilon) t -= std::ceil(t - hi - epsilon);
    if (t < lo - epsilon || t > hi + epsilon) return std::nullopt;
    return turn_t{std::clamp(t, lo, hi)};
}
double Radians(turn_t angle) {
    const double result = radian_t{angle}.value();
    if (!std::isfinite(result)) throw std::invalid_argument{"Invalid joint angle"};
    return result;
}
}  // namespace

DoubleJointedArm::DoubleJointedArm(MotorIO& shoulder, MotorIO& elbow, DoubleJointedArmConfig cfg,
    wpi::log::DataLog& log, wpi::nt::NetworkTableInstance nt) : config{std::move(cfg)} {
    if (config.L1.value() <= 0 || config.L2.value() <= 0 || !std::isfinite((config.L1 + config.L2).value()))
        throw std::invalid_argument{"Invalid arm lengths"};
    pair = std::make_unique<detail::MotorPair>(shoulder, elbow, config.shoulder, config.elbow,
                                              config.maxVoltage, config.telemetryRoot, log, nt);
}
DoubleJointedArm::~DoubleJointedArm() = default;

wpi::math::Translation2d DoubleJointedArm::ForwardKinematics(turn_t shoulder, turn_t elbow) const {
    const double s = Radians(shoulder), e = Radians(elbow), end = s + e;
    if (!std::isfinite(end)) throw std::invalid_argument{"Invalid combined angle"};
    return wpi::math::Translation2d{config.L1 * std::cos(s) + config.L2 * std::cos(end),
                                    config.L1 * std::sin(s) + config.L2 * std::sin(end)};
}

std::optional<JointAngles> DoubleJointedArm::InverseKinematics(wpi::math::Translation2d target,
                                                             bool elbowUp) const {
    const double x = target.X().value(), y = target.Y().value(), radius = std::hypot(x, y);
    const double a = config.L1.value(), b = config.L2.value();
    if (!std::isfinite(radius) || radius > a + b + 1e-14 * (a + b) ||
        radius < std::abs(a - b) * (1 - 1e-14)) return std::nullopt;
    const double cosine = (radius * radius - a * a - b * b) / (2 * a * b);
    if (!std::isfinite(cosine)) return std::nullopt;
    const double bend = (elbowUp ? -1 : 1) * std::acos(std::clamp(cosine, -1., 1.));
    const auto elbow = Fit(bend, config.elbow);
    if (!elbow) return std::nullopt;
    if (radius == 0 && a == b)
        return JointAngles{std::clamp(turn_t{}, config.shoulder.minimum, config.shoulder.maximum), *elbow};
    const auto shoulder = Fit(std::atan2(y, x) - std::atan2(b * std::sin(bend), a + b * std::cos(bend)),
                              config.shoulder);
    if (!shoulder) return std::nullopt;
    return JointAngles{*shoulder, *elbow};
}

bool DoubleJointedArm::SetGoal(JointAngles goal) { return pair->Set(goal.shoulder, goal.elbow); }
bool DoubleJointedArm::SetTarget(wpi::math::Translation2d target, bool elbowUp) {
    if (auto goal = InverseKinematics(target, elbowUp)) return SetGoal(*goal);
    Stop();
    return false;
}
void DoubleJointedArm::Periodic() { pair->Periodic(); }
void DoubleJointedArm::Stop() { pair->Stop(); }
bool DoubleJointedArm::AtGoal() const { return pair->AtGoal(); }
std::optional<JointAngles> DoubleJointedArm::Measured() const {
    if (!pair->feedback) return std::nullopt;
    return JointAngles{pair->feedback->a, pair->feedback->b};
}

std::array<wpi::math::Transform3d, 3> DoubleJointedArm::Chain(JointAngles angles) const {
    using wpi::math::Transform3d;
    const auto pitch = [](turn_t angle) {
        return wpi::math::Rotation3d{radian_t{}, radian_t{-Radians(angle)}, radian_t{}};
    };
    return {Transform3d{meter_t{}, meter_t{}, meter_t{}, pitch(angles.shoulder)},
            Transform3d{config.L1, meter_t{}, meter_t{}, pitch(angles.elbow)},
            Transform3d{config.L2, meter_t{}, meter_t{}, wpi::math::Rotation3d{}}};
}
}  // namespace chargerlib