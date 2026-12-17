#pragma once

#include "wpi/units/angle.hpp"
#include "wpi/units/angular_velocity.hpp"
#include "wpi/util/struct/Struct.hpp"

namespace chargerlib {

struct GyroInputs {
    wpi::units::turn_t yaw{};  // Continuous; counterclockwise is positive viewed from above.
    wpi::units::turn_t pitch{};
    wpi::units::turn_t roll{};
    wpi::units::turns_per_second_t yawRate{};
    bool connected = false; // Numeric fields are last-good diagnostics when false.
};

class GyroIO {
public:
    virtual ~GyroIO() = default;
    virtual void UpdateInputs(GyroInputs& out) const = 0;
    virtual void ResetYaw(wpi::units::turn_t yaw) = 0;
};

}  // namespace chargerlib

template <>
struct wpi::util::Struct<chargerlib::GyroInputs> {
    static constexpr std::string_view GetTypeName() { return "ChargerLibGyroInputsV2"; }
    static constexpr size_t GetSize() { return 33; }
    static constexpr std::string_view GetSchema() {
        return "double yawTurns;double pitchTurns;double rollTurns;double yawTurnsPerSecond;bool connected";
    }

    static void Pack(std::span<uint8_t> data, const chargerlib::GyroInputs& value) {
        wpi::util::PackStruct(data.subspan(0, 8), value.yaw.value());
        wpi::util::PackStruct(data.subspan(8, 8), value.pitch.value());
        wpi::util::PackStruct(data.subspan(16, 8), value.roll.value());
        wpi::util::PackStruct(data.subspan(24, 8), value.yawRate.value());
        wpi::util::PackStruct(data.subspan(32, 1), value.connected);
    }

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