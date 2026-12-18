#pragma once
#include <cmath>
#include "chargerlib/core/AbsoluteEncoderIO.hpp"
#include "rev/SparkAbsoluteEncoder.h"

namespace chargerlib::rev {
/// SPARK absolute feedback using native turns and turns/s, not RPM.
class SparkAbsoluteEncoderIO final : public AbsoluteEncoderIO {
public:
    /// Borrow the encoder; keep its controller alive and use native conversion factors.
    explicit SparkAbsoluteEncoderIO(const ::rev::spark::SparkAbsoluteEncoder& encoder) : encoder{encoder} {}
    /// Wrap valid position to one turn and reject invalid or nonfinite signals.
    static AbsoluteEncoderInputs Decode(const ::rev::util::Signal<double>& p,
                                        const ::rev::util::Signal<double>& v) {
        if (!p.IsValid() || !v.IsValid() || !std::isfinite(p.Get()) || !std::isfinite(v.Get())) return {};
        return {wpi::units::turn_t{p.Get() - std::floor(p.Get())},
                wpi::units::turns_per_second_t{v.Get()}, true};
    }
    /// Fill the sensor snapshot; check connected before using the readings.
    void UpdateInputs(AbsoluteEncoderInputs& out) const override {
        out = Decode(encoder.GetPosition(), encoder.GetVelocity());
    }
private:
    const ::rev::spark::SparkAbsoluteEncoder& encoder;
};
}
