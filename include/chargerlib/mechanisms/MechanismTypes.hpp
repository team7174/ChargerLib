#pragma once

#include <cstdint>
#include <cmath>
#include <optional>
#include <stdexcept>
#include "wpi/math/trajectory/ExponentialProfile.hpp"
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

/// Recorded roller control mode.
enum class RollerMode : std::uint8_t { Disabled = 0, Voltage = 1, Velocity = 2 };
/// Recorded control mode for pivot and linear profiles.
enum class ProfiledMode : std::uint8_t { Disabled = 0, Voltage = 1, ProfiledPosition = 2 };

/// Voltage-limited motion model in output turns or meters.
template<class Distance>
struct ExponentialProfileConfig {
    using Profile = wpi::math::ExponentialProfile<Distance, wpi::units::volts>;
    wpi::units::volt_t maxVoltage{};
    typename Profile::kV_t kV{};
    typename Profile::kA_t kA{};
    /// Reject nonpositive or nonfinite model parameters.
    void Validate() const {
        for (double value : {maxVoltage.value(), kV.value(), kA.value()}) {
            if (!std::isfinite(value) || value <= 0)
                throw std::invalid_argument{"Invalid exponential profile characteristics"};
        }
    }
};

/// Reference speed and acceleration limits in turns/s and turns/s squared.
struct ProfileConstraints {
    wpi::units::turns_per_second_t maxVelocity{};
    wpi::units::turns_per_second_squared_t maxAcceleration{};
    /// Require finite positive angular limits.
    void Validate() const;
};

/// Reference speed and acceleration limits in m/s and m/s squared.
struct LinearProfileConstraints {
    wpi::units::meters_per_second_t maxVelocity{};
    wpi::units::meters_per_second_squared_t maxAcceleration{};
    /// Require finite positive linear limits.
    void Validate() const;
};

/// Roller logging root and output speed tolerance.
struct RollerConfig {
    std::string telemetryRoot;
    wpi::units::turns_per_second_t velocityTolerance{};
    /// Check roller configuration before use.
    void Validate() const;
};

/// Pivot travel in turns, profile limits and calibration tolerances. Apply absolute zero once.
struct PivotConfig {
    std::string telemetryRoot;
    wpi::units::turn_t minPosition{}, maxPosition{};
    ProfileConstraints constraints;
    wpi::units::turn_t positionTolerance{}, absoluteZeroOffset{};
    wpi::units::turn_t continuityTolerance{0.025}; // Relative step allowance beyond velocity-based travel.
    wpi::units::turn_t absoluteTolerance{0.005}; // Sensor disagreement beyond one sample of skew.
    std::optional<ExponentialProfileConfig<wpi::units::turns>> exponentialProfile{};
    /// Check travel bounds, constraints and calibration settings.
    void Validate() const;
};

/// Linear travel and distance per output turn in meters. Establish zero separately.
struct LinearConfig {
    std::string telemetryRoot;
    wpi::units::meter_t minPosition{}, maxPosition{}, metersPerTurn{};
    LinearProfileConstraints constraints;
    wpi::units::meter_t positionTolerance{};
    std::optional<ExponentialProfileConfig<wpi::units::meters>> exponentialProfile{};
    /// Check travel bounds, conversion and profile constraints.
    void Validate() const;
};

/// Roller request, speed status and piece detection for telemetry.
struct RollerState {
    RollerMode mode = RollerMode::Disabled;
    wpi::units::volt_t targetVoltage{};
    wpi::units::turns_per_second_t targetVelocity{};
    bool atTarget = false;
    bool gamePieceDetected = false;
};

/// Angular goal, reference and measured position in turns with tracking status.
struct PivotState {
    wpi::units::turn_t goalPosition{}, setpointPosition{};
    wpi::units::turns_per_second_t setpointVelocity{};
    wpi::units::turn_t measuredPosition{};
    bool atGoal = false;
    ProfiledMode activeMode = ProfiledMode::Disabled;
};

/// Linear goal, reference and measured position in meters with tracking status.
struct LinearState {
    wpi::units::meter_t goalPosition{}, setpointPosition{};
    wpi::units::meters_per_second_t setpointVelocity{};
    wpi::units::meter_t measuredPosition{};
    bool atGoal = false;
    ProfiledMode activeMode = ProfiledMode::Disabled;
};

namespace detail {
/// Shared fixed-width serialization for angular and linear profile snapshots.
template <typename State>
struct ProfiledStateCodec {
    /// Return the packed byte count, excluding native padding.
    static constexpr size_t GetSize() { return 34; }
    /// Encode in schema order into at least GetSize() writable bytes.
    static void Pack(std::span<std::uint8_t> data, const State& state) {
        wpi::util::PackStruct(data.subspan<0, 8>(), state.goalPosition.value());
        wpi::util::PackStruct(data.subspan<8, 8>(), state.setpointPosition.value());
        wpi::util::PackStruct(data.subspan<16, 8>(), state.setpointVelocity.value());
        wpi::util::PackStruct(data.subspan<24, 8>(), state.measuredPosition.value());
        wpi::util::PackStruct(data.subspan<32, 1>(), state.atGoal);
        wpi::util::PackStruct(data.subspan<33, 1>(), static_cast<std::uint8_t>(state.activeMode));
    }
    /// Decode one record from at least GetSize() bytes in schema order.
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

/// WPILib wire codec for RollerState.
template <>
struct wpi::util::Struct<chargerlib::RollerState> {
    /// Return the stable wire name used to match recorded data.
    static constexpr std::string_view GetTypeName() { return "ChargerLibRollerState"; }
    /// Return the packed byte count, excluding native padding.
    static constexpr size_t GetSize() { return 19; }
    /// Describe serialized fields in wire order.
    static constexpr std::string_view GetSchema() {
        return "uint8 mode;double targetVolts;double targetVelocityTurnsPerSecond;bool atTarget;bool gamePieceDetected";
    }
    /// Encode in schema order into at least GetSize() writable bytes.
    static void Pack(std::span<std::uint8_t> data, const chargerlib::RollerState& state) {
        wpi::util::PackStruct(data.subspan<0, 1>(), static_cast<std::uint8_t>(state.mode));
        wpi::util::PackStruct(data.subspan<1, 8>(), state.targetVoltage.value());
        wpi::util::PackStruct(data.subspan<9, 8>(), state.targetVelocity.value());
        wpi::util::PackStruct(data.subspan<17, 1>(), state.atTarget);
        wpi::util::PackStruct(data.subspan<18, 1>(), state.gamePieceDetected);
    }
    /// Decode one record from at least GetSize() bytes in schema order.
    static chargerlib::RollerState Unpack(std::span<const std::uint8_t> data) {
        return {static_cast<chargerlib::RollerMode>(wpi::util::UnpackStruct<std::uint8_t>(data.subspan<0, 1>())),
                wpi::units::volt_t{wpi::util::UnpackStruct<double>(data.subspan<1, 8>())},
                wpi::units::turns_per_second_t{wpi::util::UnpackStruct<double>(data.subspan<9, 8>())},
                wpi::util::UnpackStruct<bool>(data.subspan<17, 1>()),
                wpi::util::UnpackStruct<bool>(data.subspan<18, 1>())};
    }
};

/// WPILib wire codec for PivotState.
template <>
struct wpi::util::Struct<chargerlib::PivotState> : chargerlib::detail::ProfiledStateCodec<chargerlib::PivotState> {
    /// Return the stable wire name used to match recorded data.
    static constexpr std::string_view GetTypeName() { return "ChargerLibPivotState"; }
    /// Describe serialized fields in wire order.
    static constexpr std::string_view GetSchema() {
        return "double goalPositionTurns;double setpointPositionTurns;double setpointVelocityTurnsPerSecond;"
               "double measuredPositionTurns;bool atGoal;uint8 activeMode";
    }
};

/// WPILib wire codec for LinearState.
template <>
struct wpi::util::Struct<chargerlib::LinearState> : chargerlib::detail::ProfiledStateCodec<chargerlib::LinearState> {
    /// Return the stable wire name used to match recorded data.
    static constexpr std::string_view GetTypeName() { return "ChargerLibLinearState"; }
    /// Describe serialized fields in wire order.
    static constexpr std::string_view GetSchema() {
        return "double goalPositionMeters;double setpointPositionMeters;double setpointVelocityMetersPerSecond;"
               "double measuredPositionMeters;bool atGoal;uint8 activeMode";
    }
};

static_assert(wpi::util::StructSerializable<chargerlib::RollerState>);
static_assert(wpi::util::StructSerializable<chargerlib::PivotState>);
static_assert(wpi::util::StructSerializable<chargerlib::LinearState>);