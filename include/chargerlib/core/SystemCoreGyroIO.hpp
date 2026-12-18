#pragma once
#include <optional>
#include "chargerlib/core/TelemetryManager.hpp"
#include "wpi/hardware/imu/OnboardIMU.hpp"

namespace chargerlib {
/// SystemCore IMU, disconnected on desktop. Sample at least twice per revolution.
class SystemCoreGyroIO final : public GyroIO {
public:
    /// Select the physical controller mounting orientation.
    explicit SystemCoreGyroIO(wpi::OnboardIMU::MountOrientation mount = wpi::OnboardIMU::LANDSCAPE);
    /// Read continuous yaw, tilt and vertical angular velocity.
    void UpdateInputs(GyroInputs& out) const override;
    /// Make the next reading relative to this yaw.
    void ResetYaw(wpi::units::turn_t yaw) override;
    /// Populate only the IMU hook, preserving other host samples.
    void Feed(TelemetryManager::SystemInputs& samples) const;
private:
    mutable std::optional<wpi::OnboardIMU> imu;
    mutable std::optional<double> previous;
    mutable GyroInputs last;
};
}