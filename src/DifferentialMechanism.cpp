#include "chargerlib/mechanisms/DifferentialMechanism.hpp"
#include "MotorPair.hpp"

namespace chargerlib {
DifferentialMechanism::DifferentialMechanism(MotorIO& left, MotorIO& right, DifferentialConfig cfg,
    wpi::log::DataLog& log, wpi::nt::NetworkTableInstance nt)
    : config{std::move(cfg)}, pair{std::make_unique<detail::MotorPair>(left, right, config.tilt,
        config.twist, config.maxVoltage, config.telemetryRoot, log, nt,
        std::pair{config.leftRatio, config.rightRatio})} {}

DifferentialMechanism::~DifferentialMechanism() = default;

DifferentialAngles DifferentialMechanism::ForwardKinematics(DifferentialShafts shafts) const {
    const auto [tilt, twist] = pair->Decode(shafts.left, shafts.right);
    if (!std::isfinite(tilt.value()) || !std::isfinite(twist.value()))
        throw std::invalid_argument{"Invalid shaft positions"};
    return {tilt, twist};
}

DifferentialShafts DifferentialMechanism::InverseKinematics(DifferentialAngles axes) const {
    const auto left = (axes.tilt + axes.twist) * config.leftRatio;
    const auto right = (axes.tilt - axes.twist) * config.rightRatio;
    if (!std::isfinite(left.value()) || !std::isfinite(right.value()))
        throw std::invalid_argument{"Invalid differential coordinates"};
    return {left, right};
}

bool DifferentialMechanism::SetGoal(DifferentialAngles goal) { return pair->Set(goal.tilt, goal.twist); }
void DifferentialMechanism::Periodic() { pair->Periodic(); }
void DifferentialMechanism::Stop() { pair->Stop(); }
bool DifferentialMechanism::AtGoal() const { return pair->AtGoal(); }
std::optional<DifferentialAngles> DifferentialMechanism::Measured() const {
    if (!pair->feedback) return std::nullopt;
    return DifferentialAngles{pair->feedback->a, pair->feedback->b};
}
}  // namespace chargerlib