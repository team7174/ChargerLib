#include "chargerlib/core/MotorIOSim.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "wpi/math/system/Models.hpp"
#include "wpi/system/RobotController.hpp"

namespace chargerlib {
namespace {

auto MakePlant(const wpi::math::DCMotor& motor, wpi::units::kilogram_square_meter_t inertia,
               const MotorConfig& config) {
    if (!std::isfinite(inertia.value()) || inertia.value() <= 0.0 ||
        !std::isfinite(config.gearRatio) || config.gearRatio <= 0.0 ||
        !std::isfinite(config.positionKp.value()) || config.positionKp.value() < 0.0 ||
        !std::isfinite(config.velocityKp.value()) || config.velocityKp.value() < 0.0) {
        throw std::invalid_argument{"Invalid motor simulation inertia, gearing or gains"};
    }
    // This factory supplies rotational dynamics only; it does not model gravity.
    return wpi::math::Models::SingleJointedArmFromPhysicalConstants(motor, inertia, config.gearRatio);
}

void RequireFinite(double value) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument{"Motor setpoint must be finite"};
    }
}

}  // namespace

MotorIOSim::MotorIOSim(wpi::math::DCMotor motor, wpi::units::kilogram_square_meter_t inertia,
                       MotorConfig config, BatterySimManager& battery)
    : motor{motor}, config{config}, sim{MakePlant(motor, inertia, config), motor},
      registration{battery.Register([this] { return inputs.currentDraw; })} {}

void MotorIOSim::UpdateInputs(MotorInputs& out) const {
    out = inputs;
}

void MotorIOSim::SetVoltage(wpi::units::volt_t voltage) {
    RequireFinite(voltage.value());
    voltageTarget = voltage;
    mode = Mode::Voltage;
}

void MotorIOSim::SetPosition(wpi::units::turn_t target) {
    RequireFinite(target.value());
    positionTarget = target;
    mode = Mode::Position;
}

void MotorIOSim::SetVelocity(wpi::units::turns_per_second_t target) {
    RequireFinite(target.value());
    velocityTarget = target;
    mode = Mode::Velocity;
}

void MotorIOSim::Disable() {
    mode = Mode::Disabled;
    sim.SetInputVoltage({});
    inputs.appliedVoltage = {};
    inputs.currentDraw = {};
}

void MotorIOSim::Step(wpi::units::second_t dt) {
    if (!std::isfinite(dt.value()) || dt.value() <= 0.0) {
        throw std::invalid_argument{"Motor simulation timestep must be positive and finite"};
    }
    wpi::units::volt_t requested{};
    switch (mode) {
        case Mode::Disabled:
            break;
        case Mode::Voltage:
            requested = voltageTarget;
            break;
        case Mode::Position:
            requested = config.positionKp * (positionTarget - inputs.position);
            break;
        case Mode::Velocity:
            requested = config.velocityKp * (velocityTarget - inputs.velocity) +
                        motor.Voltage({}, velocityTarget * config.gearRatio);
            break;
    }
    const auto supply = wpi::RobotController::GetBatteryVoltage();
    const auto available = std::isfinite(supply.value()) && supply.value() > 0.0
        ? supply : wpi::units::volt_t{};
    sim.SetInputVoltage(std::clamp(requested, -available, available));
    sim.Update(dt);
    inputs.position = sim.GetAngularPosition();
    inputs.velocity = sim.GetAngularVelocity();
    inputs.appliedVoltage = sim.GetInputVoltage();
    inputs.currentDraw = mode == Mode::Disabled ? wpi::units::ampere_t{} :
        std::max(wpi::units::ampere_t{}, sim.GetCurrentDraw());
}

}  // namespace chargerlib