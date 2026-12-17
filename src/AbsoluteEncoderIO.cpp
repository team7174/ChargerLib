#include "chargerlib/core/AbsoluteEncoderIO.hpp"

#include <cmath>
#include <stdexcept>

#include "wpi/hal/HAL.h"

using wpi::units::turn_t;
using wpi::units::turns_per_second_t;

namespace chargerlib {
namespace {
double RequireFinite(double value) {
    if (!std::isfinite(value)) throw std::invalid_argument{"Encoder value must be finite"};
    return value;
}

double WrapTurns(double value) {
    const auto remainder = std::fmod(value, 1.0);
    const auto wrapped = remainder < 0.0 ? 1.0 + remainder : remainder;
    return wrapped >= 1.0 ? 0.0 : wrapped;
}
}  // namespace

DutyCycleAbsoluteEncoderIO::DutyCycleAbsoluteEncoderIO(int channel, turn_t offset, bool inverted)
    : encoder{channel}, offset{RequireFinite(offset.value())}, inverted{inverted} {}

void DutyCycleAbsoluteEncoderIO::UpdateInputs(AbsoluteEncoderInputs& out) const {
    out = {lastPosition, {}, false};
    if (!encoder.IsConnected()) {
        lastTime.reset();
        return;
    }
    const double raw = encoder.Get();
    if (!std::isfinite(raw)) {
        lastTime.reset();
        return;
    }
    const double calibrated = WrapTurns(raw) - WrapTurns(offset.value());
    const turn_t position{WrapTurns(inverted ? -calibrated : calibrated)};
    const auto now = HAL_GetMonotonicTime();  // Nanoseconds in the HAL clock domain.
    if (lastTime && now > *lastTime && now - *lastTime <= 100'000'000) {
        const double delta = std::remainder((position - lastPosition).value(), 1.0);
        out.velocity = turns_per_second_t{delta * 1e9 / static_cast<double>(now - *lastTime)};
    }
    lastTime = now;
    lastPosition = position;
    out.absolutePosition = position;
    out.connected = true;
}

void AbsoluteEncoderIOSim::SetPosition(turn_t position) {
    inputs.absolutePosition = turn_t{WrapTurns(RequireFinite(position.value()))};
}

void AbsoluteEncoderIOSim::SetVelocity(turns_per_second_t velocity) {
    RequireFinite(velocity.value());
    inputs.velocity = velocity;
}

void AbsoluteEncoderIOSim::SetConnected(bool connected) { inputs.connected = connected; }
void AbsoluteEncoderIOSim::UpdateInputs(AbsoluteEncoderInputs& out) const { out = inputs; }

}  // namespace chargerlib