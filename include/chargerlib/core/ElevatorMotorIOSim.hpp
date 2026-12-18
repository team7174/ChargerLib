#pragma once
#include <optional>
#include "chargerlib/core/MotorIOSim.hpp"
#include "wpi/simulation/ElevatorSim.hpp"

namespace chargerlib {
/// Carriage mass, drum radius and travel in meters.
struct ElevatorSimConfig {
    wpi::units::kilogram_t mass;
    wpi::units::meter_t radius;
    wpi::units::meter_t minimum, maximum, start;
    bool gravity = true;
};

/// Models a vertical carriage with physical stops and a simulated switch.
class ElevatorMotorIOSim final : public SimMotorController {
public:
    /// Register once with the shared battery; keep it alive for this plant.
    ElevatorMotorIOSim(wpi::math::DCMotor model, ElevatorSimConfig physical,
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
    double circumference;
    wpi::sim::ElevatorSim plant;
};
}  // namespace chargerlib
