#include "chargerlib/core/ElevatorMotorIOSim.hpp"
#include <numbers>

namespace chargerlib {
namespace {
wpi::sim::ElevatorSim MakePlant(wpi::math::DCMotor model, ElevatorSimConfig p, double ratio) {
    if (!std::isfinite(p.mass.value()) || p.mass.value() <= 0 ||
        !std::isfinite(p.radius.value()) || p.radius.value() <= 0 ||
        !std::isfinite(p.minimum.value()) || !std::isfinite(p.maximum.value()) ||
        !std::isfinite(p.start.value()) || p.minimum >= p.maximum || p.start < p.minimum || p.start > p.maximum)
        throw std::invalid_argument{"Invalid Elevator simulation parameters"};
    return wpi::sim::ElevatorSim{model, ratio, p.mass,
        p.radius, p.minimum, p.maximum, p.gravity, p.start};
}
}

ElevatorMotorIOSim::ElevatorMotorIOSim(wpi::math::DCMotor model, ElevatorSimConfig physical,
                               MotorConfig config, BatterySimManager& battery)
    : SimMotorController{model, config, battery}, direction{config.inverted ? -1.0 : 1.0},
      circumference{2 * std::numbers::pi * physical.radius.value()},
      plant{MakePlant(model, physical, config.gearRatio)} {
    inputs.position = wpi::units::turn_t{physical.start.value() / circumference};
}

void ElevatorMotorIOSim::Advance(wpi::units::volt_t voltage, wpi::units::second_t dt, bool) {
    plant.SetInputVoltage(direction * voltage);
    plant.Update(dt);
    inputs.position = wpi::units::turn_t{plant.GetPosition().value() / circumference};
    inputs.velocity = wpi::units::turns_per_second_t{plant.GetVelocity().value() / circumference};
}
}  // namespace chargerlib
