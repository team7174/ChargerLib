#pragma once
#include <cmath>
#include "chargerlib/core/AbsoluteEncoderIO.hpp"
#include "rev/SparkAbsoluteEncoder.h"

namespace chargerlib::rev {
class SparkAbsoluteEncoderIO final : public AbsoluteEncoderIO {
public:
    explicit SparkAbsoluteEncoderIO(const ::rev::spark::SparkAbsoluteEncoder& encoder) : encoder{encoder} {}
    static AbsoluteEncoderInputs Decode(const ::rev::util::Signal<double>& p,
                                        const ::rev::util::Signal<double>& v) {
        if (!p.IsValid() || !v.IsValid() || !std::isfinite(p.Get()) || !std::isfinite(v.Get())) return {};
        return {wpi::units::turn_t{p.Get() - std::floor(p.Get())},
                wpi::units::turns_per_second_t{v.Get()}, true};
    }
    void UpdateInputs(AbsoluteEncoderInputs& out) const override {
        out = Decode(encoder.GetPosition(), encoder.GetVelocity());
    }
private:
    const ::rev::spark::SparkAbsoluteEncoder& encoder;
};
}
