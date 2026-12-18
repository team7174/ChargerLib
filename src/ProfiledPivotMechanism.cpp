#include "chargerlib/mechanisms/ProfiledPivotMechanism.hpp"

#include <utility>

#include "MechanismControl.hpp"
#include "wpi/driverstation/RobotState.hpp"
#include "wpi/smartdashboard/MechanismLigament2d.hpp"

namespace chargerlib {
using namespace wpi::units;

ProfiledPivotMechanism::ProfiledPivotMechanism(MotorIO& motor, PivotConfig config,
        AbsoluteEncoderIO* encoder, wpi::MechanismLigament2d* ligament)
    : ProfiledPivotMechanism{motor, detail::Validated(std::move(config)), wpi::DataLogManager::GetLog(),
                             wpi::nt::NetworkTableInstance::GetDefault(), encoder, ligament} {}

ProfiledPivotMechanism::ProfiledPivotMechanism(MotorIO& motor, PivotConfig config, wpi::log::DataLog& log,
        wpi::nt::NetworkTableInstance instance, AbsoluteEncoderIO* encoder, wpi::MechanismLigament2d* ligament)
    : motor{motor}, config{detail::Validated(std::move(config))}, encoder{encoder}, ligament{ligament},
      limits{this->config.constraints}, motorLog{this->config.telemetryRoot + "/MotorInputs", log, instance},
      stateLog{this->config.telemetryRoot + "/State", log, instance},
      thermal{motor.GetMotorConfig(), this->config.telemetryRoot, log, instance} {
    if (encoder) {
        encoderLog.emplace(this->config.telemetryRoot + "/AbsoluteEncoderInputs", log, instance);
        calibrationLog.emplace(this->config.telemetryRoot + "/Calibrated", log, instance);
        motor.Disable();
    } else {
        offset = turn_t{};
    }
}

std::optional<turn_t> ProfiledPivotMechanism::ResolveAbsolute() const {
    const double raw = absolute.absolutePosition.value();
    if (!absolute.connected || !std::isfinite(raw) || raw < 0.0 || raw >= 1.0) return std::nullopt;
    const double angle = raw - std::fmod(config.absoluteZeroOffset.value(), 1.0);
    const double first = std::ceil(config.minPosition.value() - angle);
    const double last = std::floor(config.maxPosition.value() - angle);
    // Beyond double's consecutive-integer range we cannot prove uniqueness.
    if (first != last || !std::isfinite(first) || std::abs(first) >= 0x1p53) return std::nullopt;
    const turn_t resolved{angle + first};
    if (resolved < config.minPosition || resolved > config.maxPosition) return std::nullopt;
    return resolved;
}

void ProfiledPivotMechanism::SetGoal(turn_t target, std::optional<ProfileConstraints> constraints) {
    detail::RequireFinite(*this, target);
    const auto selected = constraints.value_or(config.constraints);
    if (constraints || !config.exponentialProfile) detail::ValidateConstraints(*this, selected);
    useExponential = config.exponentialProfile.has_value() && !constraints;
    if (!IsCalibrated()) return;
    limits = selected;
    goal = std::clamp(target, config.minPosition, config.maxPosition);
    command = ProfiledMode::ProfiledPosition;
}

void ProfiledPivotMechanism::SetVoltage(volt_t requested) {
    detail::RequireFinite(*this, requested);
    if (!IsCalibrated()) return;
    reference.reset();
    voltage = requested;
    command = ProfiledMode::Voltage;
}

void ProfiledPivotMechanism::Stop() {
    command = ProfiledMode::Disabled;
    reference.reset();
    goal = {};
    voltage = {};
    state = {.measuredPosition = state.measuredPosition};
    motor.Disable();
}

bool ProfiledPivotMechanism::AtGoal(turn_t tolerance) const {
    return IsCalibrated() && command == ProfiledMode::ProfiledPosition &&
           state.activeMode == ProfiledMode::ProfiledPosition && !wpi::RobotState::IsDisabled() &&
           reference && reference->position == goal && reference->velocity == turns_per_second_t{} &&
           detail::HasFeedback(inputs) && detail::Within(state.measuredPosition, goal, tolerance);
}

void ProfiledPivotMechanism::Periodic(second_t dt) {
    if (!detail::Finite(dt) || dt.value() <= 0.0) {
        Stop();
        throw std::invalid_argument{"Mechanism timestep must be positive and finite"};
    }
    const auto previous = inputs;
    motor.UpdateInputs(inputs);
    if (encoder) encoder->UpdateInputs(absolute);
    // A reboot can zero the relative sensor even between two successful polls.
    // Allow one sample of skew plus the configured position uncertainty.
    const auto travel = std::max(std::abs(previous.velocity.value()), std::abs(inputs.velocity.value())) * dt.value();
    const auto slack = config.continuityTolerance.value() + 2 * travel;
    const bool jump = detail::HasFeedback(previous) &&
        std::abs((inputs.position - previous.position).value()) > slack;
    const auto angle = ResolveAbsolute();
    if (encoder && (!detail::HasFeedback(inputs) || jump || (absolute.connected && !angle))) {
        offset.reset();
    } else if (angle && !offset) {
        Stop();
        const auto candidate = *angle - inputs.position;
        if (detail::Finite(candidate) && detail::Finite(config.minPosition - candidate) &&
            detail::Finite(config.maxPosition - candidate)) offset = candidate;
    }
    const auto measured = inputs.position + offset.value_or(turn_t{});
    if (angle && offset) {
        // Never let the skew allowance mask a disagreement about an end stop.
        // Invalidate before either control mode can drive toward a false limit.
        const bool limitConflict = (*angle >= config.maxPosition && measured < config.maxPosition) ||
                                   (*angle <= config.minPosition && measured > config.minPosition);
        if (limitConflict || !detail::Finite(measured) ||
            std::abs((*angle - measured).value()) > config.absoluteTolerance.value() + travel) {
            offset.reset();
        }
    }
    const bool valid = IsCalibrated() && detail::HasFeedback(inputs) && detail::Finite(measured);
    state = {.measuredPosition = valid ? measured : turn_t{}};
    const bool ready = valid && !wpi::RobotState::IsDisabled();
    if (thermal.Update(inputs, ready && command != ProfiledMode::Disabled) || !ready) {
        Stop();
    } else if (command == ProfiledMode::Voltage) {
        motor.SetVoltage(detail::GuardVoltage(voltage, measured, config.minPosition, config.maxPosition));
    } else if (command == ProfiledMode::ProfiledPosition) {
        reference = detail::ProfileReference<Profile>(config.minPosition, config.maxPosition, goal, limits,
            {measured, inputs.velocity}, reference ? &*reference : nullptr, dt,
            useExponential ? &*config.exponentialProfile : nullptr);
        const auto target = reference->position - *offset;
        if (!detail::Finite(target) || !detail::Finite(reference->velocity)) {
            Stop();
        } else {
            motor.SetPosition(target);
            state.goalPosition = goal;
            state.setpointPosition = reference->position;
            state.setpointVelocity = reference->velocity;
        }
    } else {
        motor.Disable();
    }
    state.activeMode = command;
    state.atGoal = AtGoal(config.positionTolerance);
    if (valid && ligament && detail::Finite(degree_t{measured})) ligament->SetAngle(degree_t{measured});
    motorLog.Log(inputs);
    stateLog.Log(state);
    if (encoderLog) {
        encoderLog->Log(absolute);
        calibrationLog->Log(IsCalibrated());
    }
}
}  // namespace chargerlib