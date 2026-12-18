#include "chargerlib/mechanisms/ProfiledLinearMechanism.hpp"

#include <utility>

#include "MechanismControl.hpp"
#include "wpi/driverstation/RobotState.hpp"
#include "wpi/smartdashboard/MechanismLigament2d.hpp"

namespace chargerlib {
using namespace wpi::units;

ProfiledLinearMechanism::ProfiledLinearMechanism(MotorIO& motor, LinearConfig config,
        wpi::MechanismLigament2d* ligament)
    : ProfiledLinearMechanism{motor, detail::Validated(std::move(config)), wpi::DataLogManager::GetLog(),
                              wpi::nt::NetworkTableInstance::GetDefault(), ligament} {}

ProfiledLinearMechanism::ProfiledLinearMechanism(MotorIO& motor, LinearConfig config, wpi::log::DataLog& log,
        wpi::nt::NetworkTableInstance instance, wpi::MechanismLigament2d* ligament)
    : motor{motor}, config{detail::Validated(std::move(config))}, ligament{ligament},
      limits{this->config.constraints}, motorLog{this->config.telemetryRoot + "/MotorInputs", log, instance},
      stateLog{this->config.telemetryRoot + "/State", log, instance},
      thermal{motor.GetMotorConfig(), this->config.telemetryRoot, log, instance} {}

void ProfiledLinearMechanism::SetGoal(meter_t target, std::optional<LinearProfileConstraints> constraints) {
    detail::RequireFinite(*this, target);
    const auto selected = constraints.value_or(config.constraints);
    if (constraints || !config.exponentialProfile) detail::ValidateConstraints(*this, selected);
    useExponential = config.exponentialProfile.has_value() && !constraints;
    limits = selected;
    goal = std::clamp(target, config.minPosition, config.maxPosition);
    command = ProfiledMode::ProfiledPosition;
}

void ProfiledLinearMechanism::SetVoltage(volt_t requested) {
    detail::RequireFinite(*this, requested);
    reference.reset();
    voltage = requested;
    command = ProfiledMode::Voltage;
}

void ProfiledLinearMechanism::Stop() {
    command = ProfiledMode::Disabled;
    reference.reset();
    goal = {};
    voltage = {};
    state = {.measuredPosition = state.measuredPosition};
    motor.Disable();
}

bool ProfiledLinearMechanism::AtGoal(meter_t tolerance) const {
    return command == ProfiledMode::ProfiledPosition && state.activeMode == ProfiledMode::ProfiledPosition &&
           !wpi::RobotState::IsDisabled() && reference && reference->position == goal &&
           reference->velocity == meters_per_second_t{} && detail::HasFeedback(inputs) &&
           detail::Within(state.measuredPosition, goal, tolerance);
}

void ProfiledLinearMechanism::Periodic(second_t dt) {
    if (!detail::Finite(dt) || dt.value() <= 0.0) {
        Stop();
        throw std::invalid_argument{"Mechanism timestep must be positive and finite"};
    }
    motor.UpdateInputs(inputs);
    const auto conversion = config.metersPerTurn.value();
    const meter_t measured{inputs.position.value() * conversion};
    const meters_per_second_t velocity{inputs.velocity.value() * conversion};
    const bool valid = detail::HasFeedback(inputs) && detail::Finite(measured) && detail::Finite(velocity);
    state = {.measuredPosition = valid ? measured : meter_t{}};
    const bool ready = valid && !wpi::RobotState::IsDisabled();
    if (thermal.Update(inputs, ready && command != ProfiledMode::Disabled) || !ready) {
        Stop();
    } else if (command == ProfiledMode::Voltage) {
        motor.SetVoltage(detail::GuardVoltage(voltage, measured, config.minPosition, config.maxPosition));
    } else if (command == ProfiledMode::ProfiledPosition) {
        reference = detail::ProfileReference<Profile>(config.minPosition, config.maxPosition, goal, limits,
            {measured, velocity}, reference ? &*reference : nullptr, dt,
            useExponential ? &*config.exponentialProfile : nullptr);
        const turn_t target{reference->position.value() / conversion};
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
    if (valid && ligament) ligament->SetLength(std::max(0.0, measured.value()));
    motorLog.Log(inputs);
    stateLog.Log(state);
}
}  // namespace chargerlib