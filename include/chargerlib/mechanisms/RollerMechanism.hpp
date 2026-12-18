#pragma once
#include "chargerlib/mechanisms/ThermalGuard.hpp"

#include "chargerlib/core/DigitalSensorIO.hpp"
#include "chargerlib/core/DistanceSensorIO.hpp"
#include "chargerlib/core/MotorIO.hpp"
#include "chargerlib/core/StructLogger.hpp"
#include "chargerlib/mechanisms/MechanismTypes.hpp"

namespace chargerlib {

// Borrowed IO must outlive the mechanism. Commands take effect in Periodic(),
// except Stop(), which disables immediately.
/// Controls roller voltage or speed and monitors optional piece sensors.
class RollerMechanism {
public:
    /// Borrow the motor and any sensors for the lifetime of this roller.
    RollerMechanism(MotorIO& motor, RollerConfig config,
                    DigitalSensorIO* digital = nullptr, DistanceSensorIO* distance = nullptr);
    /// Use injected telemetry sinks that outlive the roller.
    RollerMechanism(MotorIO& motor, RollerConfig config, wpi::log::DataLog& log,
                    wpi::nt::NetworkTableInstance instance,
                    DigitalSensorIO* digital = nullptr, DistanceSensorIO* distance = nullptr);
    /// Keep a single owner; copying is disabled.
    RollerMechanism(const RollerMechanism&) = delete;
    /// Keep a single owner; copying is disabled.
    RollerMechanism& operator=(const RollerMechanism&) = delete;

    /// Read sensors, apply enabled requests and log state each loop, including while disabled.
    void Periodic();
    /// Request a finite open-loop voltage in volts.
    void SetVoltage(wpi::units::volt_t voltage);
    /// Request a finite output speed in turns/s.
    void SetVelocity(wpi::units::turns_per_second_t target);
    /// Discard the request and disable output immediately on interruption.
    void Stop();
    /// True while the overtemperature warning inhibits output.
    bool IsThermalTripped() const { return thermal.Tripped(); }
    /// Compare output speed to the requested velocity within a tolerance in turns/s.
    bool AtVelocity(wpi::units::turns_per_second_t tolerance) const;
    /// Report detection by either connected sensor without stopping the motor.
    bool HasGamePiece() const { return state.gamePieceDetected; }
    /// Borrow the latest motor sample in the raw output frame; check connected first.
    const MotorInputs& GetInputs() const { return inputs; }
    /// Borrow the mechanism state from the latest periodic update.
    const RollerState& GetState() const { return state; }

private:
    MotorIO& motor;
    RollerConfig config;
    DigitalSensorIO* digital;
    DistanceSensorIO* distance;
    MotorInputs inputs;
    RollerState command;
    RollerState state;
    StructLogger<MotorInputs> motorLog;
    StructLogger<RollerState> stateLog;
    detail::ThermalGuard thermal;
};
}  // namespace chargerlib