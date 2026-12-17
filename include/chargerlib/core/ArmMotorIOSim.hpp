#pragma once
#include <optional>
#include "chargerlib/core/MotorIOSim.hpp"
#include "wpi/simulation/SingleJointedArmSim.hpp"

namespace chargerlib {
struct ArmSimConfig {
    wpi::units::kilogram_t mass;
    wpi::units::meter_t length;
    wpi::units::turn_t minimum, maximum, start;
    bool gravity = true;
    wpi::units::kilogram_square_meter_t inertia{};  // Zero estimates a uniform rod.
};

class ArmMotorIOSim final : public SimMotorController {
public:
    ArmMotorIOSim(wpi::math::DCMotor model, ArmSimConfig physical,
                   MotorConfig config, BatterySimManager& battery);
    bool AtMinLimit() const { return plant.HasHitLowerLimit(); }
    bool AtMaxLimit() const { return plant.HasHitUpperLimit(); }
    bool HomeTriggered() const { return homeOverride.value_or(AtMinLimit()); }
    void SetHomeTrigger(std::optional<bool> triggered) { homeOverride = triggered; }
private:
    std::optional<bool> homeOverride;
    void Advance(wpi::units::volt_t voltage, wpi::units::second_t dt, bool coast) override;
    double direction;
    wpi::sim::SingleJointedArmSim plant;
};
}  // namespace chargerlib
