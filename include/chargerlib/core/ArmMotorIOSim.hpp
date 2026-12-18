#pragma once
#include <optional>
#include "chargerlib/core/MotorIOSim.hpp"
#include "wpi/simulation/SingleJointedArmSim.hpp"

namespace chargerlib {
/// Arm mass, length, travel in turns and optional inertia.
struct ArmSimConfig {
    wpi::units::kilogram_t mass;
    wpi::units::meter_t length;
    wpi::units::turn_t minimum, maximum, start;
    bool gravity = true;
    wpi::units::kilogram_square_meter_t inertia{};  // Zero estimates a uniform rod.
};

/// Models a gravity-loaded arm with physical stops and a simulated switch.
class ArmMotorIOSim final : public SimMotorController {
public:
    /// Register once with the shared battery; keep it alive for this plant.
    ArmMotorIOSim(wpi::math::DCMotor model, ArmSimConfig physical,
                   MotorConfig config, BatterySimManager& battery);
    /// Report contact with the lower physical stop after stepping.
    bool AtMinLimit() const { return plant.HasHitLowerLimit(); }
    /// Report contact with the upper physical stop after stepping.
    bool AtMaxLimit() const { return plant.HasHitUpperLimit(); }
    /// Read the switch override or, by default, the lower limit.
    bool HomeTriggered() const { return homeOverride.value_or(AtMinLimit()); }
    /// Override the switch without moving stops; nullopt restores automatic sensing.
    void SetHomeTrigger(std::optional<bool> triggered) { homeOverride = triggered; }
private:
    std::optional<bool> homeOverride;
    void Advance(wpi::units::volt_t voltage, wpi::units::second_t dt, bool coast) override;
    double direction;
    wpi::sim::SingleJointedArmSim plant;
};
}  // namespace chargerlib
