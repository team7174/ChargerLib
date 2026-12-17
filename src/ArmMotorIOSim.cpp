#include "chargerlib/core/ArmMotorIOSim.hpp"
#include <numbers>

namespace chargerlib {
namespace {
wpi::sim::SingleJointedArmSim MakePlant(wpi::math::DCMotor model, ArmSimConfig p, double ratio) {
    if (!std::isfinite(p.mass.value()) || p.mass.value() <= 0 ||
        !std::isfinite(p.length.value()) || p.length.value() <= 0 ||
        !std::isfinite(p.minimum.value()) || !std::isfinite(p.maximum.value()) ||
        !std::isfinite(p.inertia.value()) || p.inertia.value() < 0 ||
        !std::isfinite(p.start.value()) || p.minimum >= p.maximum || p.start < p.minimum || p.start > p.maximum)
        throw std::invalid_argument{"Invalid Arm simulation parameters"};
    return wpi::sim::SingleJointedArmSim{model, ratio, p.inertia.value() > 0 ? p.inertia : wpi::sim::SingleJointedArmSim::EstimateMOI(p.length, p.mass),
        p.length, p.minimum, p.maximum, p.gravity, p.start};
}
}

ArmMotorIOSim::ArmMotorIOSim(wpi::math::DCMotor model, ArmSimConfig physical,
                               MotorConfig config, BatterySimManager& battery)
    : SimMotorController{model, config, battery}, direction{config.inverted ? -1.0 : 1.0},
      plant{MakePlant(model, physical, config.gearRatio)} {
    inputs.position = physical.start;
}

void ArmMotorIOSim::Advance(wpi::units::volt_t voltage, wpi::units::second_t dt, bool) {
    plant.SetInputVoltage(direction * voltage);
    plant.Update(dt);
    inputs.position = plant.GetAngle();
    inputs.velocity = plant.GetVelocity();
}
}  // namespace chargerlib
