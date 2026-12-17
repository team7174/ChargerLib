#pragma once

#include "chargerlib/core/BatterySimManager.hpp"
#include "chargerlib/core/MotorIO.hpp"
#include "wpi/math/system/DCMotor.hpp"
#include "wpi/simulation/DCMotorSim.hpp"
#include "wpi/units/moment_of_inertia.hpp"
#include "wpi/units/time.hpp"

namespace chargerlib {

class SimMotorController : public MotorIO {
public:
    SimMotorController(const SimMotorController&) = delete;
    SimMotorController& operator=(const SimMotorController&) = delete;
    void UpdateGains(const PositionGains&, const VelocityGains&) override;
    void UpdateInputs(MotorInputs& out) const override;
    void SetVoltage(wpi::units::volt_t voltage) override;
    void SetPosition(wpi::units::turn_t target) override;
    void SetVelocity(wpi::units::turns_per_second_t target) override;
    void Disable() override;
    void Step(wpi::units::second_t dt);

protected:
    SimMotorController(wpi::math::DCMotor motor, MotorConfig config, BatterySimManager& battery);
    MotorInputs inputs;
private:
    virtual void Advance(wpi::units::volt_t voltage, wpi::units::second_t dt, bool coast) = 0;
    enum class Mode { Disabled, Voltage, Position, Velocity };

    void SelectMode(Mode next);
    wpi::units::volt_t LimitVoltage(wpi::units::volt_t requested, wpi::units::volt_t supply) const;
    template <typename Error, typename Gains>
    wpi::units::volt_t ClosedLoop(Error error, const Gains& gains, wpi::units::volt_t feedforward,
                                 wpi::units::second_t dt, wpi::units::volt_t supply);

    wpi::math::DCMotor motor;
    MotorConfig config;
    Mode mode = Mode::Disabled;
    wpi::units::volt_t voltageTarget{};
    wpi::units::turn_t positionTarget{};
    wpi::units::turns_per_second_t velocityTarget{};
    double integral = 0.0;  // Error-seconds in the active mode's mechanism units.
    double previousError = 0.0;
    bool hasPreviousError = false;
    BatterySimManager::Registration registration;
};

class MotorIOSim final : public SimMotorController {
public:
    MotorIOSim(wpi::math::DCMotor motor, wpi::units::kilogram_square_meter_t inertia,
               MotorConfig config, BatterySimManager& battery);
private:
    void Advance(wpi::units::volt_t voltage, wpi::units::second_t dt, bool coast) override;
    double direction;
    wpi::sim::DCMotorSim sim;
};
}  // namespace chargerlib