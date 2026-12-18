#pragma once
#include "chargerlib/mechanisms/ThermalGuard.hpp"
#include <optional>
#include "chargerlib/core/ConnectionAlertMonitor.hpp"
#include "chargerlib/core/MotorIO.hpp"
#include "chargerlib/core/StructLogger.hpp"

namespace chargerlib {
/// Paired optional travel limits in turns and settling tolerances.
struct TurretConfig {
    std::string telemetryRoot;
    // Both absent for continuous rotation. Feedback must always be unwrapped.
    std::optional<wpi::units::turn_t> minimum{}, maximum{};
    wpi::units::turn_t positionTolerance{0.005};
    wpi::units::turns_per_second_t velocityTolerance{0.02};
    /// Check both stops are present and ordered or both absent.
    void Validate() const;
};

/// Turret control mode including limited and fault states.
enum class TurretMode : std::uint8_t { Disabled, Position, Wrapped, Velocity, Limited, Fault };
/// Requested and resolved turret motion with tracking status.
struct TurretState {
    wpi::units::turn_t goal{}, setpoint{};
    wpi::units::turns_per_second_t velocity{};
    TurretMode mode = TurretMode::Disabled;
    bool atGoal = false;
};
}  // namespace chargerlib

/// WPILib wire codec for TurretState.
template <>
struct wpi::util::Struct<chargerlib::TurretState> {
    /// Return the stable wire name used to match recorded data.
    static constexpr std::string_view GetTypeName() { return "ChargerLibTurretState"; }
    /// Return the packed byte count, excluding native padding.
    static constexpr size_t GetSize() { return 26; }
    /// Describe serialized fields in wire order.
    static constexpr std::string_view GetSchema() {
        return "double goalTurns;double setpointTurns;double velocityTurnsPerSecond;uint8 mode;bool atGoal";
    }
    /// Encode in schema order into at least GetSize() writable bytes.
    static void Pack(std::span<std::uint8_t> data, const chargerlib::TurretState& state) {
        wpi::util::PackStruct(data.subspan<0, 8>(), state.goal.value());
        wpi::util::PackStruct(data.subspan<8, 8>(), state.setpoint.value());
        wpi::util::PackStruct(data.subspan<16, 8>(), state.velocity.value());
        wpi::util::PackStruct(data.subspan<24, 1>(), static_cast<std::uint8_t>(state.mode));
        wpi::util::PackStruct(data.subspan<25, 1>(), state.atGoal);
    }
    /// Decode one record from at least GetSize() bytes in schema order.
    static chargerlib::TurretState Unpack(std::span<const std::uint8_t> data) {
        return {wpi::units::turn_t{wpi::util::UnpackStruct<double>(data.subspan<0, 8>())},
                wpi::units::turn_t{wpi::util::UnpackStruct<double>(data.subspan<8, 8>())},
                wpi::units::turns_per_second_t{wpi::util::UnpackStruct<double>(data.subspan<16, 8>())},
                static_cast<chargerlib::TurretMode>(wpi::util::UnpackStruct<std::uint8_t>(data.subspan<24, 1>())),
                wpi::util::UnpackStruct<bool>(data.subspan<25, 1>())};
    }
};

namespace chargerlib {
/// Controls a turret using calibrated, continuous output turns. Stops are sampled, not physical
/// barriers.
class TurretMechanism {
public:
    /// Borrow a motor with unwrapped feedback and longer-lived telemetry sinks.
    TurretMechanism(MotorIO& motor, TurretConfig config,
                    wpi::log::DataLog& log = wpi::DataLogManager::GetLog(),
                    wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::GetDefault());
    /// Request an explicit position in continuous output turns.
    void SetPosition(wpi::units::turn_t goal);
    /// Choose the nearest legal equivalent heading or the angularly closest stop.
    void SetWrappedPosition(wpi::units::turn_t heading);
    /// Request turns/s; outward travel is blocked at a configured stop.
    void SetVelocity(wpi::units::turns_per_second_t velocity);
    /// Discard the request and disable output immediately on interruption.
    void Stop();
    /// True while the overtemperature warning inhibits output.
    bool IsThermalTripped() const { return thermal.Tripped(); }
    /// Check feedback and travel each loop, even while disabled. Reissue after feedback loss.
    void Periodic();
    /// Borrow the latest motor sample in the raw output frame; check connected first.
    const MotorInputs& GetInputs() const { return inputs; }
    /// Borrow the mechanism state from the latest periodic update.
    const TurretState& GetState() const { return state; }
private:
    void Request(TurretState next);
    wpi::units::turn_t Resolve() const;
    MotorIO& motor;
    TurretConfig config;
    MotorInputs inputs;
    TurretState command, state;
    StructLogger<MotorInputs> motorLog;
    StructLogger<TurretState> stateLog;
    detail::ThermalGuard thermal;
    ConnectionAlertMonitor health;
};
}  // namespace chargerlib