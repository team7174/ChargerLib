#pragma once

#include "chargerlib/core/DigitalSensorIO.hpp"
#include "chargerlib/core/DistanceSensorIO.hpp"
#include "chargerlib/core/MotorIO.hpp"
#include "chargerlib/core/StructLogger.hpp"
#include "chargerlib/mechanisms/MechanismTypes.hpp"

namespace chargerlib {

// Borrowed IO must outlive the mechanism. Commands take effect in Periodic(),
// except Stop(), which disables immediately.
class RollerMechanism {
public:
    RollerMechanism(MotorIO& motor, RollerConfig config,
                    DigitalSensorIO* digital = nullptr, DistanceSensorIO* distance = nullptr);
    RollerMechanism(MotorIO& motor, RollerConfig config, wpi::log::DataLog& log,
                    wpi::nt::NetworkTableInstance instance,
                    DigitalSensorIO* digital = nullptr, DistanceSensorIO* distance = nullptr);
    RollerMechanism(const RollerMechanism&) = delete;
    RollerMechanism& operator=(const RollerMechanism&) = delete;

    void Periodic();
    void SetVoltage(wpi::units::volt_t voltage);
    void SetVelocity(wpi::units::turns_per_second_t target);
    void Stop();
    bool AtVelocity(wpi::units::turns_per_second_t tolerance) const;
    bool HasGamePiece() const { return state.gamePieceDetected; }
    const MotorInputs& GetInputs() const { return inputs; }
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
};
}  // namespace chargerlib