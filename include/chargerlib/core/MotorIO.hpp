#pragma once

#include <cmath>
#include <optional>
#include <vector>
#include <set>
#include <stdexcept>

#include "wpi/units/angle.hpp"
#include "wpi/units/angular_acceleration.hpp"
#include "wpi/units/angular_velocity.hpp"
#include "wpi/units/current.hpp"
#include "wpi/units/temperature.hpp"
#include "wpi/units/time.hpp"
#include "wpi/units/voltage.hpp"
#include "wpi/util/struct/Struct.hpp"

namespace chargerlib {

// Position and velocity are measured at the mechanism output shaft.
/// Leader output turns, turns/s, voltage and temperature with group supply amps. Check connected
/// first.
struct MotorInputs {
    wpi::units::turn_t position{};
    wpi::units::turns_per_second_t velocity{};
    wpi::units::volt_t appliedVoltage{};
    wpi::units::ampere_t currentDraw{};
    wpi::units::celsius_t temperature{};
    bool connected = false;
};

/// Voltage feedforward terms referenced to output motion.
struct MotorFeedforwardGains {
    wpi::units::volt_t kS{};
    decltype(wpi::units::volt_t{} / wpi::units::turns_per_second_t{}) kV{};
    decltype(wpi::units::volt_t{} / wpi::units::turns_per_second_squared_t{}) kA{};
};

/// Voltage PID gains for output position error in turns.
struct PositionGains : MotorFeedforwardGains {
    decltype(wpi::units::volt_t{} / wpi::units::turn_t{}) kP{2.0};
    decltype(wpi::units::volt_t{} / (wpi::units::turn_t{} * wpi::units::second_t{})) kI{};
    decltype(wpi::units::volt_t{} / wpi::units::turns_per_second_t{}) kD{};
};

/// Voltage PID gains for output speed error in turns/s.
struct VelocityGains : MotorFeedforwardGains {
    decltype(wpi::units::volt_t{} / wpi::units::turns_per_second_t{}) kP{0.2};
    decltype(wpi::units::volt_t{} / wpi::units::turn_t{}) kI{};
    decltype(wpi::units::volt_t{} / wpi::units::turns_per_second_squared_t{}) kD{};
};

/// Follower CAN ID and direction relative to its leader.
struct MotorFollower { int deviceId; bool opposed = false; };

/// Reject duplicate or out-of-range IDs on the shared bus.
inline void ValidateFollowers(int leader, const std::vector<MotorFollower>& group, int maxId) {
    std::set<int> ids{leader};
    for (auto f : group) {
        if (f.deviceId < 0 || f.deviceId > maxId || !ids.insert(f.deviceId).second)
            throw std::invalid_argument{"Invalid or duplicate follower CAN ID"};
    }
}

/// Motor turns per output turn, polarity, neutral mode, per-device limits and gains.
struct MotorConfig {
    double gearRatio = 1.0;  // Motor turns per mechanism turn.
    bool inverted = false;
    bool brakeMode = true;
    wpi::units::ampere_t supplyCurrentLimit{40};
    wpi::units::ampere_t statorCurrentLimit{80};
    PositionGains position;
    VelocityGains velocity;
    std::optional<wpi::units::celsius_t> thermalCutoff = std::nullopt;
    wpi::units::celsius_t thermalResumeMargin{5.0};
    /// Seconds from neutral to full output; zero bypasses slew limiting.
    wpi::units::second_t openLoopRampPeriod{0.0};
    /// Position and velocity output ramp, independent of open loop.
    wpi::units::second_t closedLoopRampPeriod{0.0};

    /// Validate both gain sets before replacing them; return false if unchanged.
    bool ReplaceGains(const PositionGains& p, const VelocityGains& v) {
        auto next = *this;
        next.position = p;
        next.velocity = v;
        next.Validate();
        const auto same = [](const auto& a, const auto& b) {
            return a.kP.value() == b.kP.value() && a.kI.value() == b.kI.value() &&
                   a.kD.value() == b.kD.value() && a.kS.value() == b.kS.value() &&
                   a.kV.value() == b.kV.value() && a.kA.value() == b.kA.value();
        };
        if (same(position, p) && same(velocity, v)) return false;
        *this = next;
        return true;
    }

    /// Reject invalid gearing, current limits or nonfinite gains.
    void Validate() const {
        for (auto period : {openLoopRampPeriod, closedLoopRampPeriod}) {
            if (!std::isfinite(period.value()) || period.value() < 0)
                throw std::invalid_argument{"Invalid motor ramp period"};
        }
        const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
        const auto validGains = [](const auto& g) {
            const auto valid = [](auto gain) { return std::isfinite(gain.value()) && gain.value() >= 0.0; };
            return valid(g.kP) && valid(g.kI) && valid(g.kD) && valid(g.kS) && valid(g.kV) && valid(g.kA);
        };
        if ((thermalCutoff && !positive(thermalCutoff->value())) || !positive(thermalResumeMargin.value()))
            throw std::invalid_argument{"Invalid thermal cutoff or resume margin"};
        if (!positive(gearRatio) || !positive(supplyCurrentLimit.value()) || !positive(statorCurrentLimit.value()) ||
            !validGains(position) || !validGains(velocity)) {
            throw std::invalid_argument{"Invalid motor gearing, current limits or gains"};
        }
    }
};

/// Controls one motor group in output units. Reject nonfinite requests and stop on interruption.
class MotorIO {
public:
    /// Supply the validated motor settings at mechanism construction; legacy IO opts out.
    virtual MotorConfig GetMotorConfig() const { return {}; }
    /// Request live position and velocity gains where supported, without persisting to flash.
    virtual void UpdateGains(const PositionGains&, const VelocityGains&) {}
    /// Allow destruction through the IO interface.
    virtual ~MotorIO() = default;
    /// Read group feedback; do not control from a disconnected snapshot.
    virtual void UpdateInputs(MotorInputs& out) const = 0;
    /// Request a finite open-loop voltage in volts.
    virtual void SetVoltage(wpi::units::volt_t voltage) = 0;
    /// Request a finite position in output turns.
    virtual void SetPosition(wpi::units::turn_t target) = 0;
    /// Request a finite output speed in turns/s.
    virtual void SetVelocity(wpi::units::turns_per_second_t target) = 0;
    /// Cancel active motor output.
    virtual void Disable() = 0;
};

}  // namespace chargerlib

/// WPILib wire codec for MotorInputs.
template <>
struct wpi::util::Struct<chargerlib::MotorInputs> {
    /// Return the stable wire name used to match recorded data.
    static constexpr std::string_view GetTypeName() { return "ChargerLibMotorInputsV2"; }
    /// Return the packed byte count, excluding native padding.
    static constexpr size_t GetSize() { return 40 + wpi::util::Struct<bool>::GetSize(); }
    /// Describe serialized fields in wire order.
    static constexpr std::string_view GetSchema() {
        return "double positionTurns;double velocityTurnsPerSecond;double appliedVolts;double currentAmps;"
               "double temperatureCelsius;bool connected";
    }

    /// Encode in schema order into at least GetSize() writable bytes.
    static void Pack(std::span<uint8_t> data, const chargerlib::MotorInputs& value) {
        wpi::util::PackStruct(data.subspan(0, 8), value.position.value());
        wpi::util::PackStruct(data.subspan(8, 8), value.velocity.value());
        wpi::util::PackStruct(data.subspan(16, 8), value.appliedVoltage.value());
        wpi::util::PackStruct(data.subspan(24, 8), value.currentDraw.value());
        wpi::util::PackStruct(data.subspan(32, 8), value.temperature.value());
        wpi::util::PackStruct(data.subspan(40, 1), value.connected);
    }

    /// Decode one record from at least GetSize() bytes in schema order.
    static chargerlib::MotorInputs Unpack(std::span<const uint8_t> data) {
        return {
            wpi::units::turn_t{wpi::util::UnpackStruct<double>(data.subspan(0, 8))},
            wpi::units::turns_per_second_t{wpi::util::UnpackStruct<double>(data.subspan(8, 8))},
            wpi::units::volt_t{wpi::util::UnpackStruct<double>(data.subspan(16, 8))},
            wpi::units::ampere_t{wpi::util::UnpackStruct<double>(data.subspan(24, 8))},
            wpi::units::celsius_t{wpi::util::UnpackStruct<double>(data.subspan(32, 8))},
            wpi::util::UnpackStruct<bool>(data.subspan(40, 1)),
        };
    }
};

static_assert(wpi::util::StructSerializable<chargerlib::MotorInputs>);