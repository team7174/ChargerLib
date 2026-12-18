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
    config.Validate();
    if (!std::isfinite(inertia.value()) || inertia.value() <= 0.0) {
        throw std::invalid_argument{"Motor simulation inertia must be positive and finite"};
    }
    // This factory supplies rotational dynamics only; it does not model gravity.
    return wpi::math::Models::SingleJointedArmFromPhysicalConstants(motor, inertia, config.gearRatio);
}

void RequireFinite(MotorIO& motor, double value) {
    if (!std::isfinite(value)) {
        motor.Disable();
        throw std::invalid_argument{"Motor setpoint must be finite"};
    }
}

double Sign(double value) {
    return (value > 0.0) - (value < 0.0);
}

}  // namespace

MotorIOSim::MotorIOSim(wpi::math::DCMotor motor, wpi::units::kilogram_square_meter_t inertia,
                       MotorConfig config, BatterySimManager& battery)
    : SimMotorController{motor, config, battery}, direction{config.inverted ? -1.0 : 1.0},
      sim{MakePlant(motor, inertia, config), motor} {}

void SimMotorController::UpdateGains(const PositionGains& p, const VelocityGains& v) {
    try {
        if (config.ReplaceGains(p, v)) { integral = 0; hasPreviousError = false; }
    } catch (...) { Disable(); throw; }
}

SimMotorController::SimMotorController(wpi::math::DCMotor model, MotorConfig settings, BatterySimManager& battery)
    : inputs{.temperature = wpi::units::celsius_t{25}, .connected = true}, motor{model}, config{settings},
      registration{battery.Register([this] { return inputs.currentDraw; })} { config.Validate(); }

void SimMotorController::UpdateInputs(MotorInputs& out) const {
    out = inputs;
}

void SimMotorController::SetVoltage(wpi::units::volt_t voltage) {
    RequireFinite(*this, voltage.value());
    voltageTarget = voltage;
    SelectMode(Mode::Voltage);
}

void SimMotorController::SetPosition(wpi::units::turn_t target) {
    RequireFinite(*this, target.value());
    positionTarget = target;
    SelectMode(Mode::Position);
}

void SimMotorController::SetVelocity(wpi::units::turns_per_second_t target) {
    RequireFinite(*this, target.value());
    velocityTarget = target;
    SelectMode(Mode::Velocity);
}

void SimMotorController::Disable() {
    SelectMode(Mode::Disabled);
    inputs.appliedVoltage = {};
    inputs.currentDraw = {};
}

void SimMotorController::SelectMode(Mode next) {
    if (next != mode) {
        mode = next;
        integral = 0.0;
        previousError = 0.0;
        hasPreviousError = false;
    }
}

wpi::units::volt_t SimMotorController::LimitVoltage(wpi::units::volt_t requested, wpi::units::volt_t supply) const {
    using wpi::units::volt_t;
    if (supply.value() <= 0.0 || !std::isfinite(requested.value())) {
        return {};
    }
    const double rail = supply.value();
    const double emf = motor.Voltage({}, inputs.velocity * (config.inverted ? -config.gearRatio : config.gearRatio)).value();
    const double resistance = motor.R.value();
    const double statorDrop = config.statorCurrentLimit.value() * resistance;
    const double low = std::max(-rail, emf - statorDrop);
    const double high = std::min(rail, emf + statorDrop);
    // External overspeed can make the stator bound physically unreachable at this rail.
    if (low > high) {
        return volt_t{std::clamp(emf, -rail, rail)};
    }
    // V * (V - emf) / R <= supply * supplyCurrentLimit. The feasible
    // interval is between the two roots, including regenerative operation.
    const double halfEmf = emf / 2.0;
    const double span = std::hypot(halfEmf, std::sqrt(rail * config.supplyCurrentLimit.value() * resistance));
    return volt_t{std::clamp(requested.value(), std::max(low, halfEmf - span), std::min(high, halfEmf + span))};
}

template <typename Error, typename Gains>
wpi::units::volt_t SimMotorController::ClosedLoop(Error error, const Gains& gains, wpi::units::volt_t feedforward,
                                        wpi::units::second_t dt, wpi::units::volt_t supply) {
    using wpi::units::volt_t;
    const double e = error.value();
    const double derivative = hasPreviousError ? (e - previousError) / dt.value() : 0.0;
    hasPreviousError = true;
    previousError = e;
    const double base = gains.kP.value() * e + gains.kD.value() * derivative + feedforward.value();
    const double direction = config.inverted ? -1.0 : 1.0;
    const double candidate = gains.kI.value() == 0.0 ? 0.0 : integral + e * dt.value();
    const double requested = base + gains.kI.value() * candidate;
    const double limited = direction * LimitVoltage(volt_t{direction * requested}, supply).value();
    if (std::isfinite(requested) && (requested - limited) * e <= 1e-9) {
        integral = candidate;
    }
    return volt_t{base + gains.kI.value() * integral};
}

void SimMotorController::Step(wpi::units::second_t dt) {
    if (!std::isfinite(dt.value()) || dt.value() <= 0.0) {
        Disable();
        throw std::invalid_argument{"Motor simulation timestep must be positive and finite"};
    }
    const double direction = config.inverted ? -1.0 : 1.0;
    const auto supply = wpi::RobotController::GetBatteryVoltage();
    const auto available = std::isfinite(supply.value()) && supply.value() > 0.0
        ? supply : wpi::units::volt_t{};
    wpi::units::volt_t requested{};
    switch (mode) {
        case Mode::Disabled:
            break;
        case Mode::Voltage:
            requested = voltageTarget;
            break;
        case Mode::Position: {
            const auto error = positionTarget - inputs.position;
            requested = ClosedLoop(error, config.position, config.position.kS * Sign(error.value()), dt, available);
            break;
        }
        case Mode::Velocity:
            requested = ClosedLoop(velocityTarget - inputs.velocity, config.velocity,
                config.velocity.kS * Sign(velocityTarget.value()) + config.velocity.kV * velocityTarget,
                dt, available);
            break;
    }
    auto output = direction * requested;
    const auto ramp = mode == Mode::Voltage ? config.openLoopRampPeriod : config.closedLoopRampPeriod;
    if (mode != Mode::Disabled && ramp.value() > 0 && std::isfinite(output.value())) {
        const auto step = wpi::units::volt_t{12.0 * dt.value() / ramp.value()};
        output = std::clamp(output, inputs.appliedVoltage - step, inputs.appliedVoltage + step);
    }
    const auto applied = mode == Mode::Disabled ? wpi::units::volt_t{} : LimitVoltage(output, available);
    const auto stator = motor.Current(inputs.velocity * (config.inverted ? -config.gearRatio : config.gearRatio), applied);
    Advance(applied, dt, mode == Mode::Disabled && !config.brakeMode);
    inputs.appliedVoltage = applied;
    inputs.currentDraw = mode == Mode::Disabled || available.value() <= 0.0 ? wpi::units::ampere_t{} :
        std::max(wpi::units::ampere_t{}, wpi::units::ampere_t{applied * stator / available});
}

void MotorIOSim::Advance(wpi::units::volt_t applied, wpi::units::second_t dt, bool coast) {
    sim.SetInputVoltage(applied);
    if (coast) {
        const auto velocity = sim.GetAngularVelocity();
        sim.SetState(sim.GetAngularPosition() + velocity * dt, velocity);
    } else {
        sim.Update(dt);
    }
    inputs.position = direction * sim.GetAngularPosition();
    inputs.velocity = direction * sim.GetAngularVelocity();
}
}  // namespace chargerlib