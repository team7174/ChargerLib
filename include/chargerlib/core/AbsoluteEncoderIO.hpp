#pragma once

#include <cstdint>
#include <optional>

#include "wpi/hardware/rotation/DutyCycleEncoder.hpp"
#include "wpi/units/angle.hpp"
#include "wpi/units/angular_velocity.hpp"
#include "wpi/util/struct/Struct.hpp"

namespace chargerlib {

/// Single-turn position, speed in turns/s and sample health.
struct AbsoluteEncoderInputs {
    wpi::units::turn_t absolutePosition{};  // [0, 1) turns for concrete adapters.
    wpi::units::turns_per_second_t velocity{};
    bool connected = false;
};

/// Reads an absolute angle independently of motor zero.
class AbsoluteEncoderIO {
public:
    /// Allow destruction through the IO interface.
    virtual ~AbsoluteEncoderIO() = default;
    /// Fill the sensor snapshot; check connected before using the readings.
    virtual void UpdateInputs(AbsoluteEncoderInputs& out) const = 0;
};

/// Duty-cycle encoder with velocity estimated from the shortest turn delta.
class DutyCycleAbsoluteEncoderIO final : public AbsoluteEncoderIO {
public:
    // Subtract raw zero offset before inversion. Velocity aliases at half a turn per sample.
    /// Set the raw zero in turns before applying inversion.
    explicit DutyCycleAbsoluteEncoderIO(int channel, wpi::units::turn_t offset = {}, bool inverted = false);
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

/// Injects independent position, velocity and connection readings.
class AbsoluteEncoderIOSim final : public AbsoluteEncoderIO {
public:
    /// Supply the absolute reading in turns.
    void SetPosition(wpi::units::turn_t position);
    /// Supply angular speed in turns/s without integrating position.
    void SetVelocity(wpi::units::turns_per_second_t velocity);
    /// Inject a disconnect or restore connectivity for recovery tests.
    void SetConnected(bool connected);
    /// Fill the sensor snapshot; check connected before using the readings.
    void UpdateInputs(AbsoluteEncoderInputs& out) const override;

private:
    AbsoluteEncoderInputs inputs;
};

}  // namespace chargerlib

/// WPILib wire codec for AbsoluteEncoderInputs.
template <>
struct wpi::util::Struct<chargerlib::AbsoluteEncoderInputs> {
    /// Return the stable wire name used to match recorded data.
    static constexpr std::string_view GetTypeName() { return "ChargerLibAbsoluteEncoderInputs"; }
    /// Return the packed byte count, excluding native padding.
    static constexpr size_t GetSize() { return 17; }
    /// Describe serialized fields in wire order.
    static constexpr std::string_view GetSchema() {
        return "double absolutePositionTurns;double velocityTurnsPerSecond;bool connected";
    }
    /// Encode in schema order into at least GetSize() writable bytes.
    static void Pack(std::span<uint8_t> data, const chargerlib::AbsoluteEncoderInputs& value) {
        wpi::util::PackStruct(data.subspan<0, 8>(), value.absolutePosition.value());
        wpi::util::PackStruct(data.subspan<8, 8>(), value.velocity.value());
        wpi::util::PackStruct(data.subspan<16, 1>(), value.connected);
    }
    /// Decode one record from at least GetSize() bytes in schema order.
    static chargerlib::AbsoluteEncoderInputs Unpack(std::span<const uint8_t> data) {
        return {wpi::units::turn_t{wpi::util::UnpackStruct<double>(data.subspan<0, 8>())},
                wpi::units::turns_per_second_t{wpi::util::UnpackStruct<double>(data.subspan<8, 8>())},
                wpi::util::UnpackStruct<bool>(data.subspan<16, 1>())};
    }
};

static_assert(wpi::util::StructSerializable<chargerlib::AbsoluteEncoderInputs>);