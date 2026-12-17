#pragma once

#include <optional>

#include "chargerlib/core/AbsoluteEncoderIO.hpp"
#include "chargerlib/core/MotorIO.hpp"
#include "chargerlib/core/StructLogger.hpp"
#include "chargerlib/mechanisms/MechanismTypes.hpp"
#include "wpi/math/trajectory/TrapezoidProfile.hpp"

namespace wpi { class MechanismLigament2d; }

namespace chargerlib {

// IO and ligament are borrowed. The encoder establishes and checks the software
// frame; commands submitted before calibration are never replayed.
class ProfiledPivotMechanism {
public:
    ProfiledPivotMechanism(MotorIO& motor, PivotConfig config, AbsoluteEncoderIO* encoder = nullptr,
                          wpi::MechanismLigament2d* ligament = nullptr);
    ProfiledPivotMechanism(MotorIO& motor, PivotConfig config, wpi::log::DataLog& log,
                          wpi::nt::NetworkTableInstance instance, AbsoluteEncoderIO* encoder = nullptr,
                          wpi::MechanismLigament2d* ligament = nullptr);
    ProfiledPivotMechanism(const ProfiledPivotMechanism&) = delete;
    ProfiledPivotMechanism& operator=(const ProfiledPivotMechanism&) = delete;

    void SetGoal(wpi::units::turn_t goal, std::optional<ProfileConstraints> constraints = std::nullopt);
    void SetVoltage(wpi::units::volt_t voltage);
    void Stop();
    void Periodic(wpi::units::second_t dt);
    bool AtGoal(wpi::units::turn_t tolerance) const;
    bool IsCalibrated() const { return offset.has_value(); }
    const MotorInputs& GetInputs() const { return inputs; }
    const PivotState& GetState() const { return state; }

private:
    using Profile = wpi::math::TrapezoidProfile<wpi::units::turns>;
    std::optional<wpi::units::turn_t> ResolveAbsolute() const;

    MotorIO& motor;
    PivotConfig config;
    AbsoluteEncoderIO* encoder;
    wpi::MechanismLigament2d* ligament;
    MotorInputs inputs;
    AbsoluteEncoderInputs absolute;
    std::optional<wpi::units::turn_t> offset;
    ProfiledMode command = ProfiledMode::Disabled;
    ProfileConstraints limits;
    wpi::units::turn_t goal{};
    wpi::units::volt_t voltage{};
    std::optional<Profile::State> reference;
    PivotState state;
    StructLogger<MotorInputs> motorLog;
    StructLogger<PivotState> stateLog;
    std::optional<StructLogger<AbsoluteEncoderInputs>> encoderLog;
    std::optional<StructLogger<bool>> calibrationLog;
};
}  // namespace chargerlib