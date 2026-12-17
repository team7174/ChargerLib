#include "chargerlib/core/DistanceSensorIO.hpp"

#include <cmath>
#include <stdexcept>

namespace chargerlib {
namespace {
void RequireDistance(wpi::units::meter_t distance) {
    if (!std::isfinite(distance.value()) || distance.value() < 0) {
        throw std::invalid_argument{"Distance must be finite and nonnegative"};
    }
}
}  // namespace

void DistanceSensorIOSim::SetDistance(wpi::units::meter_t distance) {
    RequireDistance(distance);
    inputs.distance = distance;
}

void DistanceSensorIOSim::SetDetectionThreshold(std::optional<wpi::units::meter_t> value) {
    if (value) RequireDistance(*value);
    threshold = value;
}

void DistanceSensorIOSim::SetDetected(bool detected) { inputs.isDetected = detected; }
void DistanceSensorIOSim::SetConnected(bool connected) { inputs.connected = connected; }

void DistanceSensorIOSim::SetSignalStrength(double strength) {
    if (!std::isfinite(strength)) throw std::invalid_argument{"Signal strength must be finite"};
    inputs.signalStrength = strength;
}

void DistanceSensorIOSim::UpdateInputs(DistanceSensorInputs& out) const {
    out = inputs;
    if (threshold) out.isDetected = inputs.distance <= *threshold;
}

}  // namespace chargerlib