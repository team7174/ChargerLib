#include "chargerlib/core/AbsoluteEncoderIO.hpp"

#include <cmath>
#include <stdexcept>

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