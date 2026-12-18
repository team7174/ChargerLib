#pragma once
#include "chargerlib/mechanisms/ThermalGuard.hpp"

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
/// Profiles a pivot with optional absolute calibration. Reissue goals after calibration loss.
class ProfiledPivotMechanism {
public:
    /// Use default telemetry; borrowed hardware and visualization must outlive the mechanism.
    ProfiledPivotMechanism(MotorIO& motor, PivotConfig config, AbsoluteEncoderIO* encoder = nullptr,
                          wpi::MechanismLigament2d* ligament = nullptr);
    /// Use explicit log and NT sinks that outlive this mechanism.
    ProfiledPivotMechanism(MotorIO& motor, PivotConfig config, wpi::log::DataLog& log,
                          wpi::nt::NetworkTableInstance instance, AbsoluteEncoderIO* encoder = nullptr,
                          wpi::MechanismLigament2d* ligament = nullptr);
    /// Keep a single owner; copying is disabled.
    ProfiledPivotMechanism(const ProfiledPivotMechanism&) = delete;
    /// Keep a single owner; copying is disabled.
    ProfiledPivotMechanism& operator=(const ProfiledPivotMechanism&) = delete;

    /// Request a clamped goal in turns with optional constraints for this move.
    void SetGoal(wpi::units::turn_t goal, std::optional<ProfileConstraints> constraints = std::nullopt);
    /// Request a finite open-loop voltage in volts.
    void SetVoltage(wpi::units::volt_t voltage);
    /// Discard the request and disable output immediately on interruption.
    void Stop();
    /// True while the overtemperature warning inhibits output.
    bool IsThermalTripped() const { return thermal.Tripped(); }
    /// Pass positive elapsed seconds each cycle, including while disabled to discard requests.
    /// Angular limits constrain the reference, not the physical stopping distance.
    void Periodic(wpi::units::second_t dt);
    /// Check measured tracking within the supplied tolerance in turns.
    bool AtGoal(wpi::units::turn_t tolerance) const;
    /// Check whether the motor frame is calibrated before requesting motion.
    bool IsCalibrated() const { return offset.has_value(); }
    /// Borrow the latest motor sample in the raw output frame; check connected first.
    const MotorInputs& GetInputs() const { return inputs; }
    /// Borrow the mechanism state from the latest periodic update.
    const PivotState& GetState() const { return state; }

private:
    bool useExponential = false;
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
    detail::ThermalGuard thermal;
    std::optional<StructLogger<AbsoluteEncoderInputs>> encoderLog;
    std::optional<StructLogger<bool>> calibrationLog;
};
}  // namespace chargerlib