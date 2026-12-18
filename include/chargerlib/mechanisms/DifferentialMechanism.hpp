#pragma once
#include <memory>
#include <string>
#include "chargerlib/core/StructLogger.hpp"
#include "chargerlib/mechanisms/AxisControl.hpp"

namespace chargerlib {
/// Common and differential travel in output turns.
struct DifferentialAngles { wpi::units::turn_t tilt{}, twist{}; };
/// Signed shaft coordinates as reported by MotorIO.
struct DifferentialShafts { wpi::units::turn_t left{}, right{}; };
/// Signed shaft turns per mixer turn, after any gearing configured in MotorIO.
struct DifferentialConfig {
    double leftRatio = 1, rightRatio = 1;
    AxisControl tilt{}, twist{};
    wpi::units::volt_t maxVoltage{12};
    std::string telemetryRoot = "/ChargerLib/Differential";
};

/// Coupled wrist with independent axis limits and proportional voltage control.
class DifferentialMechanism {
public:
    /// Borrow the motors and both telemetry sinks. Enable thermal protection in MotorConfig.
    DifferentialMechanism(MotorIO& left, MotorIO& right, DifferentialConfig config,
        wpi::log::DataLog& log = wpi::DataLogManager::GetLog(),
        wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::GetDefault());
    /// Disable both outputs on release.
    ~DifferentialMechanism();
    /// Decode signed shaft turns; throws on invalid data.
    DifferentialAngles ForwardKinematics(DifferentialShafts shafts) const;
    /// Encode axes without clamping; throws on invalid data.
    DifferentialShafts InverseKinematics(DifferentialAngles axes) const;
    /// Clamp each axis independently. Nonfinite requests stop both motors.
    bool SetGoal(DifferentialAngles goal);
    /// Sample, check interlocks and apply bounded voltages even when called while disabled.
    void Periodic();
    /// Cancel both outputs and discard the goal.
    void Stop();
    /// True only when both measured axes track the active goal.
    bool AtGoal() const;
    /// Latest valid feedback, absent on fault.
    std::optional<DifferentialAngles> Measured() const;
private:
    DifferentialConfig config;
    std::unique_ptr<detail::MotorPair> pair;
};
}  // namespace chargerlib