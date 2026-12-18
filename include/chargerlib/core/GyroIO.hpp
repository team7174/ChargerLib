#pragma once

#include "wpi/units/angle.hpp"
#include "wpi/units/angular_velocity.hpp"
#include "wpi/util/struct/Struct.hpp"

namespace chargerlib {

/// Yaw and tilt in turns, yaw rate in turns/s and connection status.
struct GyroInputs {
    wpi::units::turn_t yaw{};  // Continuous; counterclockwise is positive viewed from above.
    wpi::units::turn_t pitch{};
    wpi::units::turn_t roll{};
    wpi::units::turns_per_second_t yawRate{};
    bool connected = false; // Numeric fields are last-good diagnostics when false.
};

/// Reads orientation and supports a caller-defined yaw reference.
class GyroIO {
public:
    /// Allow destruction through the IO interface.
    virtual ~GyroIO() = default;
    /// Fill the sensor snapshot; check connected before using the readings.
    virtual void UpdateInputs(GyroInputs& out) const = 0;
    /// Set the yaw reference in turns.
    virtual void ResetYaw(wpi::units::turn_t yaw) = 0;
};

}  // namespace chargerlib

/// WPILib wire codec for GyroInputs.
template <>
struct wpi::util::Struct<chargerlib::GyroInputs> {
    /// Return the stable wire name used to match recorded data.
    static constexpr std::string_view GetTypeName() { return "ChargerLibGyroInputsV2"; }
    /// Return the packed byte count, excluding native padding.
    static constexpr size_t GetSize() { return 33; }
    /// Describe serialized fields in wire order.
    static constexpr std::string_view GetSchema() {
        return "double yawTurns;double pitchTurns;double rollTurns;double yawTurnsPerSecond;bool connected";
    }

    /// Encode in schema order into at least GetSize() writable bytes.
    static void Pack(std::span<uint8_t> data, const chargerlib::GyroInputs& value) {
        wpi::util::PackStruct(data.subspan(0, 8), value.yaw.value());
        wpi::util::PackStruct(data.subspan(8, 8), value.pitch.value());
        wpi::util::PackStruct(data.subspan(16, 8), value.roll.value());
        wpi::util::PackStruct(data.subspan(24, 8), value.yawRate.value());
        wpi::util::PackStruct(data.subspan(32, 1), value.connected);
    }

    /// Decode one record from at least GetSize() bytes in schema order.
    static chargerlib::GyroInputs Unpack(std::span<const uint8_t> data) {
        return {
            wpi::units::turn_t{wpi::util::UnpackStruct<double>(data.subspan(0, 8))},
            wpi::units::turn_t{wpi::util::UnpackStruct<double>(data.subspan(8, 8))},
            wpi::units::turn_t{wpi::util::UnpackStruct<double>(data.subspan(16, 8))},
            wpi::units::turns_per_second_t{wpi::util::UnpackStruct<double>(data.subspan(24, 8))},
            wpi::util::UnpackStruct<bool>(data.subspan(32, 1)),
        };
    }
};

static_assert(wpi::util::StructSerializable<chargerlib::GyroInputs>);