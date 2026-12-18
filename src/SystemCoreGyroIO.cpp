#include "chargerlib/core/SystemCoreGyroIO.hpp"
#include <cmath>
#include <stdexcept>
#include "wpi/framework/RobotBase.hpp"

namespace chargerlib {
SystemCoreGyroIO::SystemCoreGyroIO(wpi::OnboardIMU::MountOrientation mount) {
    if (wpi::RobotBase::IsReal()) imu.emplace(mount);
}

void SystemCoreGyroIO::UpdateInputs(GyroInputs& out) const {
    out = last;
    out.connected = false;
    if (!imu) return;
    try {
        const double yaw = wpi::units::turn_t{imu->GetYaw()}.value();
        const auto pitch = imu->GetAngleY();
        const auto roll = imu->GetAngleX();
        const auto rate = imu->GetGyroRateZ();
        if (!std::isfinite(yaw) || !std::isfinite(pitch.value()) ||
            !std::isfinite(roll.value()) || !std::isfinite(rate.value())) return;
        const auto delta = previous ? std::remainder(yaw - *previous, 1.0) : yaw;
        last = {last.yaw + wpi::units::turn_t{delta}, pitch, roll, rate, true};
        previous = yaw;
        out = last;
    } catch (const std::exception&) { /* Retain last good values, disconnected. */ }
}

void SystemCoreGyroIO::ResetYaw(wpi::units::turn_t yaw) {
    if (!std::isfinite(yaw.value())) throw std::invalid_argument{"Invalid yaw"};
    if (!imu) return;
    imu->ResetYaw();
    previous = 0;
    last.yaw = yaw;
}

void SystemCoreGyroIO::Feed(TelemetryManager::SystemInputs& samples) const {
    UpdateInputs(samples.imu.emplace());
}
}