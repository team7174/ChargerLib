#pragma once
#include "chargerlib/core/AbsoluteEncoderIO.hpp"

namespace chargerlib {
/// Duty-cycle encoder with velocity estimated from the shortest turn delta.
class DutyCycleAbsoluteEncoderIO final : public AbsoluteEncoderIO {
public:
    // Subtract raw zero offset before inversion. Velocity aliases at half a turn per sample.
    /// Set the raw zero in turns before applying inversion.
    explicit DutyCycleAbsoluteEncoderIO(int channel, wpi::units::turn_t zeroOffset = {}, bool inverted = false,
                                        wpi::units::hertz_t minFrequency = wpi::units::hertz_t{100});
    /// Sample more often than every half turn to avoid velocity aliasing.
    void UpdateInputs(AbsoluteEncoderInputs& out) const override;

private:
    wpi::DutyCycleEncoder encoder;
    wpi::units::turn_t offset;
    bool inverted;
    mutable wpi::units::turn_t lastPosition{};
    mutable std::optional<std::int64_t> lastTime;
};

/// Short name for the DIO duty-cycle adapter.
using DutyCycleEncoderIO = DutyCycleAbsoluteEncoderIO;

}  // namespace chargerlib
