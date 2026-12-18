#pragma once
#include "chargerlib/core/MotorIO.hpp"
#include "chargerlib/mechanisms/MechanismTypes.hpp"

namespace chargerlib {
/// Motor settings paired with speed tolerance and a supply-current jam threshold.
struct MechanismPreset {
    MotorConfig motor;
    wpi::units::ampere_t jamCurrent;
    wpi::units::turns_per_second_t velocityTolerance;

    /// Compare connected output speed against the goal in turns/s.
    bool AtVelocity(const MotorInputs& sample, wpi::units::turns_per_second_t goal) const {
        return sample.connected && std::isfinite(velocityTolerance.value()) &&
            std::abs((sample.velocity - goal).value()) <= velocityTolerance.value();
    }
    // Instantaneous indication. Gate on requested motion and debounce in the host.
    /// Detect high current near zero speed; gate on motion and debounce startup in the host.
    bool Jammed(const MotorInputs& sample) const {
        return AtVelocity(sample, {}) && std::isfinite(sample.currentDraw.value()) &&
            jamCurrent.value() > 0 && sample.currentDraw >= jamCurrent;
    }
    /// Build a roller configuration using this tolerance and a unique telemetry root.
    RollerConfig Roller(std::string root) const { return {std::move(root), velocityTolerance}; }
};

/// Select coast neutral and initial flywheel thresholds.
inline MechanismPreset FlywheelPreset(MotorConfig motor = {}) {
    motor.brakeMode = false;
    motor.Validate();
    return {motor, motor.supplyCurrentLimit * 0.85, wpi::units::turns_per_second_t{1}};
}
/// Select brake neutral and initial climber thresholds; braking is not active load holding.
inline MechanismPreset ClimberPreset(MotorConfig motor = {}) {
    motor.brakeMode = true;
    motor.Validate();
    return {motor, motor.supplyCurrentLimit * 0.9, wpi::units::turns_per_second_t{0.05}};
}
}  // namespace chargerlib