#pragma once
#include <optional>
#include "chargerlib/core/MotorIOSim.hpp"
#include "wpi/simulation/ElevatorSim.hpp"

namespace chargerlib {
struct ElevatorSimConfig {
    wpi::units::kilogram_t mass;
    wpi::units::meter_t radius;
    wpi::units::meter_t minimum, maximum, start;
    bool gravity = true;
};

class ElevatorMotorIOSim final : public SimMotorController {
public:
    ElevatorMotorIOSim(wpi::math::DCMotor model, ElevatorSimConfig physical,
                   MotorConfig config, BatterySimManager& battery);
    bool AtMinLimit() const { return plant.HasHitLowerLimit(); }
    bool AtMaxLimit() const { return plant.HasHitUpperLimit(); }
    bool HomeTriggered() const { return homeOverride.value_or(AtMinLimit()); }
    void SetHomeTrigger(std::optional<bool> triggered) { homeOverride = triggered; }
private:
    std::optional<bool> homeOverride;
    void Advance(wpi::units::volt_t voltage, wpi::units::second_t dt, bool coast) override;
    double direction;
    double circumference;
    wpi::sim::ElevatorSim plant;
};
}  // namespace chargerlib
