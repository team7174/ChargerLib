#include "chargerlib/mechanisms/TurretMechanism.hpp"
#include <utility>
#include "MechanismControl.hpp"
#include "chargerlib/mechanisms/MechanismTypes.hpp"
#include "wpi/driverstation/RobotState.hpp"

namespace chargerlib {
void TurretConfig::Validate() const {
    RollerConfig{telemetryRoot, velocityTolerance}.Validate();
    if (!detail::Finite(positionTolerance) || positionTolerance.value() < 0 ||
        minimum.has_value() != maximum.has_value() ||
        (minimum && (!detail::Finite(*maximum - *minimum) || *minimum >= *maximum)))
        throw std::invalid_argument{"Invalid turret travel or tolerance"};
}

TurretMechanism::TurretMechanism(MotorIO& io, TurretConfig options, wpi::log::DataLog& log,
                                 wpi::nt::NetworkTableInstance nt)
    : motor{io}, config{detail::Validated(std::move(options))},
      motorLog{config.telemetryRoot + "/MotorInputs", log, nt},
      stateLog{config.telemetryRoot + "/State", log, nt},
      thermal{motor.GetMotorConfig(), config.telemetryRoot, log, nt} {}

void TurretMechanism::Request(TurretState next) {
    if (!detail::Finite(next.goal) || !detail::Finite(next.velocity)) {
        motor.Disable();
        command = {};
        state = {.mode = TurretMode::Fault};
        stateLog.Log(state);
        throw std::invalid_argument{"Invalid turret request"};
    }
    if (wpi::RobotState::IsDisabled()) return Stop();
    if (command.mode != next.mode || command.goal != next.goal || command.velocity != next.velocity) {
        command = next;
        state = next;
        stateLog.Log(state);
    }
}

void TurretMechanism::SetPosition(wpi::units::turn_t goal) {
    Request({.goal = goal, .mode = TurretMode::Position});
}
void TurretMechanism::SetWrappedPosition(wpi::units::turn_t heading) {
    Request({.goal = heading, .mode = TurretMode::Wrapped});
}
void TurretMechanism::SetVelocity(wpi::units::turns_per_second_t velocity) {
    Request({.velocity = velocity, .mode = TurretMode::Velocity});
}
void TurretMechanism::Stop() {
    motor.Disable();
    command = {};
    state = {};
    stateLog.Log(state);
}

wpi::units::turn_t TurretMechanism::Resolve() const {
    using wpi::units::turn_t;
    if (command.mode == TurretMode::Position)
        return config.minimum ? std::clamp(command.goal, *config.minimum, *config.maximum) : command.goal;
    const double phase = std::remainder(command.goal.value(), 1.);
    double turns = std::round(inputs.position.value() - phase);
    if (config.minimum) {
        const double low = config.minimum->value(), high = config.maximum->value();
        const double first = std::ceil(low - phase), last = std::floor(high - phase);
        if (first > last) {
            // No equivalent heading fits. Choose the angularly nearer stop.
            return low - (phase + last) <= phase + first - high ? *config.minimum : *config.maximum;
        }
        turns = std::clamp(turns, first, last);
        return turn_t{std::clamp(phase + turns, low, high)};
    }
    return turn_t{phase + turns};
}

void TurretMechanism::Periodic() {
    motor.UpdateInputs(inputs);
    health.Update(config.telemetryRoot, inputs.connected);
    state = command;
    const bool ready = detail::HasFeedback(inputs) && !wpi::RobotState::IsDisabled();
    const bool requested = command.mode != TurretMode::Disabled;
    if (thermal.Update(inputs, ready && requested) || !ready || !requested) {
        motor.Disable();
        command = {};
        state = {};
        if (IsThermalTripped() || !detail::HasFeedback(inputs)) state.mode = TurretMode::Fault;
    } else if (command.mode == TurretMode::Velocity) {
        if (config.minimum && ((inputs.position <= *config.minimum && command.velocity.value() < 0) ||
                               (inputs.position >= *config.maximum && command.velocity.value() > 0))) {
            motor.Disable();
            command = {};
            state.mode = TurretMode::Limited;
        } else {
            motor.SetVelocity(command.velocity);
            state.atGoal = detail::Within(inputs.velocity, command.velocity, config.velocityTolerance);
        }
    } else {
        state.setpoint = Resolve();
        motor.SetPosition(state.setpoint);
        state.atGoal = detail::Within(inputs.position, state.setpoint, config.positionTolerance) &&
                       detail::Within(inputs.velocity, {}, config.velocityTolerance);
    }
    LOG_STRUCT_INPUTS(motorLog, inputs);
    stateLog.Log(state);
}
}  // namespace chargerlib