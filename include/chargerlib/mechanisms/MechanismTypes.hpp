#pragma once

#include <cstdint>
#include <string>

#include "wpi/units/acceleration.hpp"
#include "wpi/units/angle.hpp"
#include "wpi/units/angular_acceleration.hpp"
#include "wpi/units/angular_velocity.hpp"
#include "wpi/units/length.hpp"
#include "wpi/units/velocity.hpp"
#include "wpi/units/voltage.hpp"
#include "wpi/util/struct/Struct.hpp"

namespace chargerlib {

enum class RollerMode : std::uint8_t { Disabled = 0, Voltage = 1, Velocity = 2 };
enum class ProfiledMode : std::uint8_t { Disabled = 0, Voltage = 1, ProfiledPosition = 2 };

struct ProfileConstraints {
    wpi::units::turns_per_second_t maxVelocity{};
    wpi::units::turns_per_second_squared_t maxAcceleration{};
    void Validate() const;
};

struct LinearProfileConstraints {
    wpi::units::meters_per_second_t maxVelocity{};
    wpi::units::meters_per_second_squared_t maxAcceleration{};
    void Validate() const;
};

struct RollerConfig {
    std::string telemetryRoot;
    wpi::units::turns_per_second_t velocityTolerance{};
    void Validate() const;
};

struct PivotConfig {
    std::string telemetryRoot;
    wpi::units::turn_t minPosition{}, maxPosition{};
    ProfileConstraints constraints;
    wpi::units::turn_t positionTolerance{}, absoluteZeroOffset{};
    wpi::units::turn_t continuityTolerance{0.025}; // Relative step allowance beyond velocity-based travel.
    wpi::units::turn_t absoluteTolerance{0.005}; // Sensor disagreement beyond one sample of skew.
    void Validate() const;
};

struct LinearConfig {
    std::string telemetryRoot;
    wpi::units::meter_t minPosition{}, maxPosition{}, metersPerTurn{};
    LinearProfileConstraints constraints;
    wpi::units::meter_t positionTolerance{};
    void Validate() const;
};

struct RollerState {
    RollerMode mode = RollerMode::Disabled;
    wpi::units::volt_t targetVoltage{};
    wpi::units::turns_per_second_t targetVelocity{};
    bool atTarget = false;
    bool gamePieceDetected = false;
};

struct PivotState {
    wpi::units::turn_t goalPosition{}, setpointPosition{};
    wpi::units::turns_per_second_t setpointVelocity{};
    wpi::units::turn_t measuredPosition{};
    bool atGoal = false;
    ProfiledMode activeMode = ProfiledMode::Disabled;
};

struct LinearState {
    wpi::units::meter_t goalPosition{}, setpointPosition{};
    wpi::units::meters_per_second_t setpointVelocity{};
    wpi::units::meter_t measuredPosition{};
    bool atGoal = false;
    ProfiledMode activeMode = ProfiledMode::Disabled;
};

namespace detail {
template <typename State>
struct ProfiledStateCodec {
    static constexpr size_t GetSize() { return 34; }
    static void Pack(std::span<std::uint8_t> data, const State& state) {
        wpi::util::PackStruct(data.subspan<0, 8>(), state.goalPosition.value());
        wpi::util::PackStruct(data.subspan<8, 8>(), state.setpointPosition.value());
        wpi::util::PackStruct(data.subspan<16, 8>(), state.setpointVelocity.value());
        wpi::util::PackStruct(data.subspan<24, 8>(), state.measuredPosition.value());
        wpi::util::PackStruct(data.subspan<32, 1>(), state.atGoal);
        wpi::util::PackStruct(data.subspan<33, 1>(), static_cast<std::uint8_t>(state.activeMode));
    }
    static State Unpack(std::span<const std::uint8_t> data) {
        using Position = decltype(State::goalPosition);
        using Velocity = decltype(State::setpointVelocity);
        return {Position{wpi::util::UnpackStruct<double>(data.subspan<0, 8>())},
                Position{wpi::util::UnpackStruct<double>(data.subspan<8, 8>())},
                Velocity{wpi::util::UnpackStruct<double>(data.subspan<16, 8>())},
                Position{wpi::util::UnpackStruct<double>(data.subspan<24, 8>())},
                wpi::util::UnpackStruct<bool>(data.subspan<32, 1>()),
                static_cast<ProfiledMode>(wpi::util::UnpackStruct<std::uint8_t>(data.subspan<33, 1>()))};
    }
};
}  // namespace detail
}  // namespace chargerlib

template <>
struct wpi::util::Struct<chargerlib::RollerState> {
    static constexpr std::string_view GetTypeName() { return "ChargerLibRollerState"; }
    static constexpr size_t GetSize() { return 19; }
    static constexpr std::string_view GetSchema() {
        return "uint8 mode;double targetVolts;double targetVelocityTurnsPerSecond;bool atTarget;bool gamePieceDetected";
    }
    static void Pack(std::span<std::uint8_t> data, const chargerlib::RollerState& state) {
        wpi::util::PackStruct(data.subspan<0, 1>(), static_cast<std::uint8_t>(state.mode));
        wpi::util::PackStruct(data.subspan<1, 8>(), state.targetVoltage.value());
        wpi::util::PackStruct(data.subspan<9, 8>(), state.targetVelocity.value());
        wpi::util::PackStruct(data.subspan<17, 1>(), state.atTarget);
        wpi::util::PackStruct(data.subspan<18, 1>(), state.gamePieceDetected);
    }
    static chargerlib::RollerState Unpack(std::span<const std::uint8_t> data) {
        return {static_cast<chargerlib::RollerMode>(wpi::util::UnpackStruct<std::uint8_t>(data.subspan<0, 1>())),
                wpi::units::volt_t{wpi::util::UnpackStruct<double>(data.subspan<1, 8>())},
                wpi::units::turns_per_second_t{wpi::util::UnpackStruct<double>(data.subspan<9, 8>())},
                wpi::util::UnpackStruct<bool>(data.subspan<17, 1>()),
                wpi::util::UnpackStruct<bool>(data.subspan<18, 1>())};
    }
};

template <>
struct wpi::util::Struct<chargerlib::PivotState> : chargerlib::detail::ProfiledStateCodec<chargerlib::PivotState> {
    static constexpr std::string_view GetTypeName() { return "ChargerLibPivotState"; }
    static constexpr std::string_view GetSchema() {
        return "double goalPositionTurns;double setpointPositionTurns;double setpointVelocityTurnsPerSecond;"
               "double measuredPositionTurns;bool atGoal;uint8 activeMode";
    }
};

template <>
struct wpi::util::Struct<chargerlib::LinearState> : chargerlib::detail::ProfiledStateCodec<chargerlib::LinearState> {
    static constexpr std::string_view GetTypeName() { return "ChargerLibLinearState"; }
    static constexpr std::string_view GetSchema() {
        return "double goalPositionMeters;double setpointPositionMeters;double setpointVelocityMetersPerSecond;"
               "double measuredPositionMeters;bool atGoal;uint8 activeMode";
    }
};

static_assert(wpi::util::StructSerializable<chargerlib::RollerState>);
static_assert(wpi::util::StructSerializable<chargerlib::PivotState>);
static_assert(wpi::util::StructSerializable<chargerlib::LinearState>);