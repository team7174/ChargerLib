#pragma once

#include "chargerlib/core/BatterySimManager.hpp"
#include "chargerlib/core/MotorIO.hpp"
#include "wpi/math/system/DCMotor.hpp"
#include "wpi/simulation/DCMotorSim.hpp"
#include "wpi/units/moment_of_inertia.hpp"
#include "wpi/units/time.hpp"

namespace chargerlib {

/// Shared simulated motor control, current limiting and battery registration.
class SimMotorController : public MotorIO {
public:
    /// Keep a single owner; copying is disabled.
    SimMotorController(const SimMotorController&) = delete;
    /// Keep a single owner; copying is disabled.
    SimMotorController& operator=(const SimMotorController&) = delete;
    /// Request live position and velocity gains where supported, without persisting to flash.
    void UpdateGains(const PositionGains&, const VelocityGains&) override;
    /// Return output settings including the optional mechanism thermal limit.
    MotorConfig GetMotorConfig() const override { return config; }
    /// Copy the simulated output state without advancing the plant.
    void UpdateInputs(MotorInputs& out) const override;
    /// Request a finite open-loop voltage in volts.
    void SetVoltage(wpi::units::volt_t voltage) override;
    /// Request a finite position in output turns.
    void SetPosition(wpi::units::turn_t target) override;
    /// Request a finite output speed in turns/s.
    void SetVelocity(wpi::units::turns_per_second_t target) override;
    /// Cancel active motor output.
    void Disable() override;
    /// Advance once per positive interval in seconds before the shared battery update.
    void Step(wpi::units::second_t dt);

protected:
    /// Register the plant with a battery that outlives it.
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

/// Simulates a geared rotational load without gravity or hard stops.
class MotorIOSim final : public SimMotorController {
public:
    /// Use the matching motor model and load inertia in kg m^2; do not register twice.
    MotorIOSim(wpi::math::DCMotor motor, wpi::units::kilogram_square_meter_t inertia,
               MotorConfig config, BatterySimManager& battery);
private:
    void Advance(wpi::units::volt_t voltage, wpi::units::second_t dt, bool coast) override;
    double direction;
    wpi::sim::DCMotorSim sim;
};
}  // namespace chargerlib