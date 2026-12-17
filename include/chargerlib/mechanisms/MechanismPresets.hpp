#pragma once
#include "chargerlib/core/MotorIO.hpp"
#include "chargerlib/mechanisms/MechanismTypes.hpp"

namespace chargerlib {
struct MechanismPreset {
    MotorConfig motor;
    wpi::units::ampere_t jamCurrent;
    wpi::units::turns_per_second_t velocityTolerance;

    bool AtVelocity(const MotorInputs& sample, wpi::units::turns_per_second_t goal) const {
        return sample.connected && std::isfinite(velocityTolerance.value()) &&
            std::abs((sample.velocity - goal).value()) <= velocityTolerance.value();
    }
    // Instantaneous indication. Gate on requested motion and debounce in the host.
    bool Jammed(const MotorInputs& sample) const {
        return AtVelocity(sample, {}) && std::isfinite(sample.currentDraw.value()) &&
            jamCurrent.value() > 0 && sample.currentDraw >= jamCurrent;
    }
    RollerConfig Roller(std::string root) const { return {std::move(root), velocityTolerance}; }
};

inline MechanismPreset FlywheelPreset(MotorConfig motor = {}) {
    motor.brakeMode = false;
    motor.Validate();
    return {motor, motor.supplyCurrentLimit * 0.85, wpi::units::turns_per_second_t{1}};
}
inline MechanismPreset ClimberPreset(MotorConfig motor = {}) {
    motor.brakeMode = true;
    motor.Validate();
    return {motor, motor.supplyCurrentLimit * 0.9, wpi::units::turns_per_second_t{0.05}};
}
}  // namespace chargerlib