#pragma once

#include "wpi/units/angle.hpp"
#include "wpi/units/angular_velocity.hpp"
#include "wpi/units/current.hpp"
#include "wpi/units/voltage.hpp"
#include "wpi/util/struct/Struct.hpp"

namespace chargerlib {

// Position and velocity are measured at the mechanism output shaft.
struct MotorInputs {
    wpi::units::turn_t position{};
    wpi::units::turns_per_second_t velocity{};
    wpi::units::volt_t appliedVoltage{};
    wpi::units::ampere_t currentDraw{};
};

struct MotorConfig {
    using PositionGain = decltype(wpi::units::volt_t{} / wpi::units::turn_t{});
    using VelocityGain = decltype(wpi::units::volt_t{} / wpi::units::turns_per_second_t{});

    double gearRatio = 1.0;  // Motor turns per mechanism turn.
    PositionGain positionKp{2.0};
    VelocityGain velocityKp{0.2};
};

class MotorIO {
public:
    virtual ~MotorIO() = default;
    virtual void UpdateInputs(MotorInputs& out) const = 0;
    virtual void SetVoltage(wpi::units::volt_t voltage) = 0;
    virtual void SetPosition(wpi::units::turn_t target) = 0;
    virtual void SetVelocity(wpi::units::turns_per_second_t target) = 0;
    virtual void Disable() = 0;
};

}  // namespace chargerlib

template <>
struct wpi::util::Struct<chargerlib::MotorInputs> {
    static constexpr std::string_view GetTypeName() { return "ChargerLibMotorInputs"; }
    static constexpr size_t GetSize() { return 32; }
    static constexpr std::string_view GetSchema() {
        return "double positionTurns;double velocityTurnsPerSecond;double appliedVolts;double currentAmps";
    }

    static void Pack(std::span<uint8_t> data, const chargerlib::MotorInputs& value) {
        wpi::util::PackStruct(data.subspan(0, 8), value.position.value());
        wpi::util::PackStruct(data.subspan(8, 8), value.velocity.value());
        wpi::util::PackStruct(data.subspan(16, 8), value.appliedVoltage.value());
        wpi::util::PackStruct(data.subspan(24, 8), value.currentDraw.value());
    }

    static chargerlib::MotorInputs Unpack(std::span<const uint8_t> data) {
        return {
            wpi::units::turn_t{wpi::util::UnpackStruct<double>(data.subspan(0, 8))},
            wpi::units::turns_per_second_t{wpi::util::UnpackStruct<double>(data.subspan(8, 8))},
            wpi::units::volt_t{wpi::util::UnpackStruct<double>(data.subspan(16, 8))},
            wpi::units::ampere_t{wpi::util::UnpackStruct<double>(data.subspan(24, 8))},
        };
    }
};

static_assert(wpi::util::StructSerializable<chargerlib::MotorInputs>);