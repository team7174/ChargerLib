#pragma once

#include <cstdint>
#include <optional>

#include "wpi/hardware/rotation/DutyCycleEncoder.hpp"
#include "wpi/units/angle.hpp"
#include "wpi/units/angular_velocity.hpp"
#include "wpi/util/struct/Struct.hpp"

namespace chargerlib {

struct AbsoluteEncoderInputs {
    wpi::units::turn_t absolutePosition{};  // [0, 1) turns for concrete adapters.
    wpi::units::turns_per_second_t velocity{};
    bool connected = false;
};

class AbsoluteEncoderIO {
public:
    virtual ~AbsoluteEncoderIO() = default;
    virtual void UpdateInputs(AbsoluteEncoderInputs& out) const = 0;
};

class DutyCycleAbsoluteEncoderIO final : public AbsoluteEncoderIO {
public:
    // Subtract raw zero offset before inversion. Velocity aliases at half a turn per sample.
    explicit DutyCycleAbsoluteEncoderIO(int channel, wpi::units::turn_t offset = {}, bool inverted = false);
    void UpdateInputs(AbsoluteEncoderInputs& out) const override;

private:
    wpi::DutyCycleEncoder encoder;
    wpi::units::turn_t offset;
    bool inverted;
    mutable wpi::units::turn_t lastPosition{};
    mutable std::optional<std::int64_t> lastTime;
};

using DutyCycleEncoderIO = DutyCycleAbsoluteEncoderIO;

class AbsoluteEncoderIOSim final : public AbsoluteEncoderIO {
public:
    void SetPosition(wpi::units::turn_t position);
    void SetVelocity(wpi::units::turns_per_second_t velocity);
    void SetConnected(bool connected);
    void UpdateInputs(AbsoluteEncoderInputs& out) const override;

private:
    AbsoluteEncoderInputs inputs;
};

}  // namespace chargerlib

template <>
struct wpi::util::Struct<chargerlib::AbsoluteEncoderInputs> {
    static constexpr std::string_view GetTypeName() { return "ChargerLibAbsoluteEncoderInputs"; }
    static constexpr size_t GetSize() { return 17; }
    static constexpr std::string_view GetSchema() {
        return "double absolutePositionTurns;double velocityTurnsPerSecond;bool connected";
    }
    static void Pack(std::span<uint8_t> data, const chargerlib::AbsoluteEncoderInputs& value) {
        wpi::util::PackStruct(data.subspan<0, 8>(), value.absolutePosition.value());
        wpi::util::PackStruct(data.subspan<8, 8>(), value.velocity.value());
        wpi::util::PackStruct(data.subspan<16, 1>(), value.connected);
    }
    static chargerlib::AbsoluteEncoderInputs Unpack(std::span<const uint8_t> data) {
        return {wpi::units::turn_t{wpi::util::UnpackStruct<double>(data.subspan<0, 8>())},
                wpi::units::turns_per_second_t{wpi::util::UnpackStruct<double>(data.subspan<8, 8>())},
                wpi::util::UnpackStruct<bool>(data.subspan<16, 1>())};
    }
};

static_assert(wpi::util::StructSerializable<chargerlib::AbsoluteEncoderInputs>);