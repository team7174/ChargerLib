#pragma once
#include <optional>
#include "chargerlib/core/ConnectionAlertMonitor.hpp"
#include "chargerlib/core/MotorIO.hpp"
#include "chargerlib/core/StructLogger.hpp"

namespace chargerlib {
struct TurretConfig {
    std::string telemetryRoot;
    // Both absent for continuous rotation. Feedback must always be unwrapped.
    std::optional<wpi::units::turn_t> minimum{}, maximum{};
    wpi::units::turn_t positionTolerance{0.005};
    wpi::units::turns_per_second_t velocityTolerance{0.02};
    void Validate() const;
};

enum class TurretMode : std::uint8_t { Disabled, Position, Wrapped, Velocity, Limited, Fault };
struct TurretState {
    wpi::units::turn_t goal{}, setpoint{};
    wpi::units::turns_per_second_t velocity{};
    TurretMode mode = TurretMode::Disabled;
    bool atGoal = false;
};
}  // namespace chargerlib

template <>
struct wpi::util::Struct<chargerlib::TurretState> {
    static constexpr std::string_view GetTypeName() { return "ChargerLibTurretState"; }
    static constexpr size_t GetSize() { return 26; }
    static constexpr std::string_view GetSchema() {
        return "double goalTurns;double setpointTurns;double velocityTurnsPerSecond;uint8 mode;bool atGoal";
    }
    static void Pack(std::span<std::uint8_t> data, const chargerlib::TurretState& state) {
        wpi::util::PackStruct(data.subspan<0, 8>(), state.goal.value());
        wpi::util::PackStruct(data.subspan<8, 8>(), state.setpoint.value());
        wpi::util::PackStruct(data.subspan<16, 8>(), state.velocity.value());
        wpi::util::PackStruct(data.subspan<24, 1>(), static_cast<std::uint8_t>(state.mode));
        wpi::util::PackStruct(data.subspan<25, 1>(), state.atGoal);
    }
    static chargerlib::TurretState Unpack(std::span<const std::uint8_t> data) {
        return {wpi::units::turn_t{wpi::util::UnpackStruct<double>(data.subspan<0, 8>())},
                wpi::units::turn_t{wpi::util::UnpackStruct<double>(data.subspan<8, 8>())},
                wpi::units::turns_per_second_t{wpi::util::UnpackStruct<double>(data.subspan<16, 8>())},
                static_cast<chargerlib::TurretMode>(wpi::util::UnpackStruct<std::uint8_t>(data.subspan<24, 1>())),
                wpi::util::UnpackStruct<bool>(data.subspan<25, 1>())};
    }
};

namespace chargerlib {
class TurretMechanism {
public:
    TurretMechanism(MotorIO& motor, TurretConfig config,
                    wpi::log::DataLog& log = wpi::DataLogManager::GetLog(),
                    wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::GetDefault());
    void SetPosition(wpi::units::turn_t goal);
    void SetWrappedPosition(wpi::units::turn_t heading);
    void SetVelocity(wpi::units::turns_per_second_t velocity);
    void Stop();
    void Periodic();
    const MotorInputs& GetInputs() const { return inputs; }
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
    ConnectionAlertMonitor health;
};
}  // namespace chargerlib