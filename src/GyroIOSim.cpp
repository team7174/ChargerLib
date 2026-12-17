#include "chargerlib/core/GyroIOSim.hpp"

#include <cmath>
#include <stdexcept>

namespace chargerlib {
namespace {

void RequireFinite(double value) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument{"Gyro simulation input must be finite"};
    }
}

}  // namespace

void GyroIOSim::UpdateInputs(GyroInputs& out) const {
    if (inputs.connected) cache = inputs;
    out = cache;
    out.connected = inputs.connected;
}

void GyroIOSim::ResetYaw(wpi::units::turn_t yaw) {
    RequireFinite(yaw.value());
    inputs.yaw = yaw;
}

void GyroIOSim::SetYawRate(wpi::units::turns_per_second_t rate) {
    RequireFinite(rate.value());
    inputs.yawRate = rate;
}

void GyroIOSim::SetTilt(wpi::units::turn_t pitch, wpi::units::turn_t roll) {
    RequireFinite(pitch.value());
    RequireFinite(roll.value());
    inputs.pitch = pitch;
    inputs.roll = roll;
}

void GyroIOSim::Step(wpi::units::second_t dt) {
    if (!std::isfinite(dt.value()) || dt.value() <= 0.0) {
        throw std::invalid_argument{"Gyro simulation timestep must be positive and finite"};
    }
    inputs.yaw += inputs.yawRate * dt;
}

}  // namespace chargerlib