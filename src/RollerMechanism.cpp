#include "chargerlib/mechanisms/RollerMechanism.hpp"

#include <utility>

#include "MechanismControl.hpp"
#include "wpi/driverstation/RobotState.hpp"

namespace chargerlib {

RollerMechanism::RollerMechanism(MotorIO& motor, RollerConfig config,
        DigitalSensorIO* digital, DistanceSensorIO* distance)
    : RollerMechanism{motor, detail::Validated(std::move(config)), wpi::DataLogManager::GetLog(),
                      wpi::nt::NetworkTableInstance::GetDefault(), digital, distance} {}

RollerMechanism::RollerMechanism(MotorIO& motor, RollerConfig config, wpi::log::DataLog& log,
        wpi::nt::NetworkTableInstance instance, DigitalSensorIO* digital, DistanceSensorIO* distance)
    : motor{motor}, config{detail::Validated(std::move(config))}, digital{digital}, distance{distance},
      motorLog{this->config.telemetryRoot + "/MotorInputs", log, instance},
      stateLog{this->config.telemetryRoot + "/State", log, instance},
      thermal{motor.GetMotorConfig(), this->config.telemetryRoot, log, instance} {}

void RollerMechanism::SetVoltage(wpi::units::volt_t voltage) {
    detail::RequireFinite(*this, voltage);
    command = {.mode = RollerMode::Voltage, .targetVoltage = voltage};
}

void RollerMechanism::SetVelocity(wpi::units::turns_per_second_t target) {
    detail::RequireFinite(*this, target);
    command = {.mode = RollerMode::Velocity, .targetVelocity = target};
}

void RollerMechanism::Stop() {
    command = {};
    state = {.gamePieceDetected = state.gamePieceDetected};
    motor.Disable();
}

bool RollerMechanism::AtVelocity(wpi::units::turns_per_second_t tolerance) const {
    return state.mode == RollerMode::Velocity && command.mode == RollerMode::Velocity &&
           state.targetVelocity == command.targetVelocity && !wpi::RobotState::IsDisabled() &&
           detail::HasFeedback(inputs) && detail::Within(inputs.velocity, state.targetVelocity, tolerance);
}

void RollerMechanism::Periodic() {
    motor.UpdateInputs(inputs);
    DigitalSensorInputs digitalInputs;
    DistanceSensorInputs distanceInputs;
    if (digital) digital->UpdateInputs(digitalInputs);
    if (distance) distance->UpdateInputs(distanceInputs);
    const bool ready = !wpi::RobotState::IsDisabled() && detail::HasFeedback(inputs);
    if (thermal.Update(inputs, ready && command.mode != RollerMode::Disabled) || !ready) {
        Stop();
    } else {
        switch (command.mode) {
            case RollerMode::Voltage: motor.SetVoltage(command.targetVoltage); break;
            case RollerMode::Velocity: motor.SetVelocity(command.targetVelocity); break;
            case RollerMode::Disabled: motor.Disable(); break;
        }
    }
    state = command;
    state.gamePieceDetected = (digitalInputs.connected && digitalInputs.triggered) ||
                              (distanceInputs.connected && distanceInputs.isDetected);
    state.atTarget = AtVelocity(config.velocityTolerance);
    motorLog.Log(inputs);
    stateLog.Log(state);
}
}  // namespace chargerlib