#pragma once
#include <array>
#include <memory>
#include <string>
#include "chargerlib/core/StructLogger.hpp"
#include "chargerlib/mechanisms/AxisControl.hpp"
#include "wpi/math/geometry/Translation2d.hpp"
#include "wpi/math/geometry/Transform3d.hpp"

namespace chargerlib {
/// Shoulder from horizontal, elbow relative to the upper arm; positive is up from +X.
struct JointAngles { wpi::units::turn_t shoulder{}, elbow{}; };

/// Positive link lengths and joint safety settings in the calibrated MotorIO frames.
struct DoubleJointedArmConfig {
    wpi::units::meter_t L1, L2;
    AxisControl shoulder{}, elbow{};
    wpi::units::volt_t maxVoltage{12};
    std::string telemetryRoot = "/ChargerLib/Arm";
};

/// Planar two-link arm with a shared stop interlock.
class DoubleJointedArm {
public:
    /// Borrow both motors and sinks; motor zero must already be established.
    DoubleJointedArm(MotorIO& shoulder, MotorIO& elbow, DoubleJointedArmConfig config,
        wpi::log::DataLog& log = wpi::DataLogManager::GetLog(),
        wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::GetDefault());
    /// Disable both outputs on release.
    ~DoubleJointedArm();
    /// Compute horizontal reach and height. Throws for nonfinite angles.
    wpi::math::Translation2d ForwardKinematics(wpi::units::turn_t shoulder,
                                              wpi::units::turn_t elbow) const;
    /// Select the negative relative bend for elbow-up; reject infeasible branches.
    std::optional<JointAngles> InverseKinematics(wpi::math::Translation2d target, bool elbowUp) const;
    /// Reject invalid or out-of-travel requests and stop both outputs.
    bool SetGoal(JointAngles goal);
    /// Request a reachable Cartesian target or stop both outputs.
    bool SetTarget(wpi::math::Translation2d target, bool elbowUp);
    /// Sample both motors before issuing either output, including while disabled.
    void Periodic();
    /// Cancel the current request immediately.
    void Stop();
    /// True only when both measured joints track the active goal.
    bool AtGoal() const;
    /// Latest valid joint feedback, absent on fault.
    std::optional<JointAngles> Measured() const;
    /// Local shoulder, elbow and tip frames for Robot3DPoseLogger::ComputeChain.
    std::array<wpi::math::Transform3d, 3> Chain(JointAngles angles) const;
private:
    DoubleJointedArmConfig config;
    std::unique_ptr<detail::MotorPair> pair;
};
}  // namespace chargerlib