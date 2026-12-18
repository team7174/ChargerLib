#pragma once
#include "chargerlib/mechanisms/ThermalGuard.hpp"

#include <optional>

#include "chargerlib/core/MotorIO.hpp"
#include "chargerlib/core/StructLogger.hpp"
#include "chargerlib/mechanisms/MechanismTypes.hpp"
#include "wpi/math/trajectory/TrapezoidProfile.hpp"

namespace wpi { class MechanismLigament2d; }

namespace chargerlib {

// IO and ligament are borrowed. MotorIO already handles motor-to-output gearing.
/// Profiles linear travel from a known zero using meters per output turn.
class ProfiledLinearMechanism {
public:
    /// Use default telemetry; borrowed hardware and visualization must outlive the mechanism.
    ProfiledLinearMechanism(MotorIO& motor, LinearConfig config, wpi::MechanismLigament2d* ligament = nullptr);
    /// Use explicit log and NT sinks that outlive this mechanism.
    ProfiledLinearMechanism(MotorIO& motor, LinearConfig config, wpi::log::DataLog& log,
                           wpi::nt::NetworkTableInstance instance, wpi::MechanismLigament2d* ligament = nullptr);
    /// Keep a single owner; copying is disabled.
    ProfiledLinearMechanism(const ProfiledLinearMechanism&) = delete;
    /// Keep a single owner; copying is disabled.
    ProfiledLinearMechanism& operator=(const ProfiledLinearMechanism&) = delete;

    /// Request a clamped goal in meters with optional constraints for this move.
    void SetGoal(wpi::units::meter_t goal, std::optional<LinearProfileConstraints> constraints = std::nullopt);
    /// Request a finite open-loop voltage in volts.
    void SetVoltage(wpi::units::volt_t voltage);
    /// Discard the request and disable output immediately on interruption.
    void Stop();
    /// True while the overtemperature warning inhibits output.
    bool IsThermalTripped() const { return thermal.Tripped(); }
    /// Pass positive elapsed seconds each cycle, including while disabled to discard requests.
    /// Travel limits constrain the reference, not the physical stopping distance.
    void Periodic(wpi::units::second_t dt);
    /// Check measured tracking within the supplied tolerance in meters.
    bool AtGoal(wpi::units::meter_t tolerance) const;
    /// Borrow the latest motor sample in the raw output frame; check connected first.
    const MotorInputs& GetInputs() const { return inputs; }
    /// Borrow the mechanism state from the latest periodic update.
    const LinearState& GetState() const { return state; }

private:
    bool useExponential = false;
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
    detail::ThermalGuard thermal;
};
}  // namespace chargerlib