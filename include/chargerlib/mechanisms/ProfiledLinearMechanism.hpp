#pragma once

#include <optional>

#include "chargerlib/core/MotorIO.hpp"
#include "chargerlib/core/StructLogger.hpp"
#include "chargerlib/mechanisms/MechanismTypes.hpp"
#include "wpi/math/trajectory/TrapezoidProfile.hpp"

namespace wpi { class MechanismLigament2d; }

namespace chargerlib {

// IO and ligament are borrowed. MotorIO already handles motor-to-output gearing.
class ProfiledLinearMechanism {
public:
    ProfiledLinearMechanism(MotorIO& motor, LinearConfig config, wpi::MechanismLigament2d* ligament = nullptr);
    ProfiledLinearMechanism(MotorIO& motor, LinearConfig config, wpi::log::DataLog& log,
                           wpi::nt::NetworkTableInstance instance, wpi::MechanismLigament2d* ligament = nullptr);
    ProfiledLinearMechanism(const ProfiledLinearMechanism&) = delete;
    ProfiledLinearMechanism& operator=(const ProfiledLinearMechanism&) = delete;

    void SetGoal(wpi::units::meter_t goal, std::optional<LinearProfileConstraints> constraints = std::nullopt);
    void SetVoltage(wpi::units::volt_t voltage);
    void Stop();
    void Periodic(wpi::units::second_t dt);
    bool AtGoal(wpi::units::meter_t tolerance) const;
    const MotorInputs& GetInputs() const { return inputs; }
    const LinearState& GetState() const { return state; }

private:
    using Profile = wpi::math::TrapezoidProfile<wpi::units::meters>;
    MotorIO& motor;
    LinearConfig config;
    wpi::MechanismLigament2d* ligament;
    MotorInputs inputs;
    ProfiledMode command = ProfiledMode::Disabled;
    LinearProfileConstraints limits;
    wpi::units::meter_t goal{};
    wpi::units::volt_t voltage{};
    std::optional<Profile::State> reference;
    LinearState state;
    StructLogger<MotorInputs> motorLog;
    StructLogger<LinearState> stateLog;
};
}  // namespace chargerlib