#pragma once

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <format>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <type_traits>

#include "chargerlib/core/MotorIO.hpp"
#include "rev/ClosedLoopTypes.h"
#include "rev/ConfigureTypes.h"
#include "rev/REVLibError.h"
#include "rev/SparkClosedLoopController.h"
#include "rev/SparkFlex.h"
#include "rev/SparkMax.h"
#include "rev/SparkRelativeEncoder.h"
#include "rev/config/SparkFlexConfig.h"
#include "rev/config/SparkMaxConfig.h"
#include "rev/util/Signal.h"
#include "wpi/hardware/bus/CANPort.hpp"
#include "wpi/system/DataLogManager.hpp"

namespace chargerlib::rev {
namespace detail {

inline constexpr double kNominalVolts = 12.0;
inline constexpr int kSignalPeriodMs = 20;
inline constexpr auto kStaleAfter = std::chrono::milliseconds{5 * kSignalPeriodMs};

/// PID and feedforward coefficients in native SPARK units.
struct NativeGains {
    double p, i, d, s, v, a;
};

/// Translated SPARK configuration for one motor.
struct Settings {
    double ratio;
    bool inverted, brake;
    int smartAmps;
    NativeGains position, velocity;
    double openSeconds, closedSeconds;
};

/// Reject nonfinite values before sending controller requests.
inline double Checked(double value) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument{"SPARK native values must be finite"};
    }
    return value;
}

/// Convert voltage-based output gains to SPARK controller units.
template <typename Gains>
NativeGains MapGains(const Gains& gains, double errorScale, double ratio) {
    // SPARK PID uses duty cycle and milliseconds; MotorIO uses volts and seconds.
    // Normalize with the same nominal voltage used by the hardware compensation.
    // FF is voltage-based, with velocity in rotor RPM and acceleration in RPM/s.
    return {Checked((gains.kP.value() / kNominalVolts) / errorScale),
            Checked((gains.kI.value() / (1000.0 * kNominalVolts)) / errorScale),
            Checked((gains.kD.value() / errorScale) * (1000.0 / kNominalVolts)),
            gains.kS.value(), Checked(gains.kV.value() / (60.0 * ratio)),
            Checked(gains.kA.value() / (60.0 * ratio))};
}

/// Validate settings and round the motor current limit down to whole amps.
inline Settings BuildConfiguration(const MotorConfig& config) {
    config.Validate();
    const double amps = config.statorCurrentLimit.value();
    if (amps < 1.0 || amps > std::numeric_limits<int>::max()) {
        throw std::invalid_argument{"SPARK Smart Current Limit must be at least 1 A and fit in an int"};
    }
    const double rpmScale = Checked(60.0 * config.gearRatio);
    // Round down so the hardware limit never exceeds the requested limit.
    return {config.gearRatio, config.inverted, config.brakeMode, static_cast<int>(std::floor(amps)),
            MapGains(config.position, config.gearRatio, config.gearRatio),
            MapGains(config.velocity, rpmScale, config.gearRatio),
            config.openLoopRampPeriod.value(), config.closedLoopRampPeriod.value()};
}

/// Apply feedback, slot gains and signal settings to the vendor configuration.
template <typename Config>
void PopulateConfig(Config& dst, const Settings& settings) {
    using ::rev::spark::ClosedLoopSlot;
    using IdleMode = ::rev::spark::SparkBaseConfig::IdleMode;
    // Smart Current Limit is motor-side, not a supply limit. The caller must
    // select a motor-appropriate limit, particularly for a NEO 550.
    // Startup resets safe parameters. Preserve the legacy zero-ramp configuration.
    if (settings.openSeconds > 0 || settings.closedSeconds > 0)
        dst.OpenLoopRampRate(settings.openSeconds).ClosedLoopRampRate(settings.closedSeconds);
    dst.Inverted(settings.inverted)
        .SetIdleMode(settings.brake ? IdleMode::kBrake : IdleMode::kCoast)
        .SmartCurrentLimit(settings.smartAmps, settings.smartAmps)
        .VoltageCompensation(kNominalVolts);
    dst.closedLoop.SetFeedbackSensor(::rev::spark::FeedbackSensor::kPrimaryEncoder);
    const auto apply = [&](ClosedLoopSlot slot, const NativeGains& g) {
        dst.closedLoop.Pid(g.p, g.i, g.d, slot);
        // Firmware ignores kV in plain position mode and kA outside MAXMotion.
        dst.closedLoop.feedForward.sva(g.s, g.v, g.a, slot);
    };
    apply(ClosedLoopSlot::kSlot0, settings.position);
    apply(ClosedLoopSlot::kSlot1, settings.velocity);
    dst.signals.PrimaryEncoderPositionAlwaysOn(true)
        .PrimaryEncoderVelocityAlwaysOn(true)
        .PrimaryEncoderPositionPeriodMs(kSignalPeriodMs)
        .PrimaryEncoderVelocityPeriodMs(kSignalPeriodMs)
        .AppliedOutputPeriodMs(kSignalPeriodMs)
        .BusVoltagePeriodMs(kSignalPeriodMs)
        .OutputCurrentPeriodMs(kSignalPeriodMs)
        .MotorTemperaturePeriodMs(kSignalPeriodMs);
}

/// Convert output turns to rotor turns using the motor ratio.
inline double RotorTurns(wpi::units::turn_t target, double ratio) {
    return Checked(Checked(target.value()) * ratio);
}

/// Convert output turns/s to rotor revolutions per minute.
inline double RotorRPM(wpi::units::turns_per_second_t target, double ratio) {
    return Checked(Checked(target.value()) * (60.0 * ratio));
}

/// Six controller signals sampled for a single feedback update.
struct Sample {
    ::rev::util::Signal<double> turns, rpm, duty, busVolts, outputAmps, tempC;
};

/// Tracks individual signal progress against a steady clock.
class Freshness {
public:
    /// Monotonic polling time for signal age checks.
    using Time = std::chrono::steady_clock::time_point;

    /// Require all channels to advance after baseline and stay fresh.
    bool Accept(const Sample& sample, Time now) {
        const std::array signals{&sample.turns, &sample.rpm, &sample.duty, &sample.busVolts,
                                 &sample.outputAmps, &sample.tempC};
        bool baseline = !lastPoll || now - *lastPoll >= kStaleAfter;
        lastPoll = now;
        for (std::size_t i = 0; i < signals.size(); ++i) {
            if (!signals[i]->IsValid()) {
                lastPoll.reset();
                return false;
            }
            baseline |= signals[i]->GetTimestamp() < channels[i].timestamp;
        }
        bool ready = !baseline;
        for (std::size_t i = 0; i < signals.size(); ++i) {
            const auto stamp = signals[i]->GetTimestamp();
            auto& channel = channels[i];
            if (baseline) {
                channel = {stamp, now, false};
            } else if (stamp != channel.timestamp) {
                channel = {stamp, now, true};
            }
            if (now - channel.lastChange >= kStaleAfter) {
                channel.advanced = false;
            }
            ready &= channel.advanced;
        }
        return ready;
    }

private:
    struct Channel {
        std::uint64_t timestamp{};
        Time lastChange{};
        bool advanced = false;
    };
    std::array<Channel, 6> channels{};
    std::optional<Time> lastPoll;
};

/// Estimate supply amps from duty and output current without regenerative charging.
inline wpi::units::ampere_t EstimateSupply(double outputAmps, double duty) {
    // Ideal input current estimate; ignores losses and does not model regeneration.
    return wpi::units::ampere_t{std::abs(outputAmps * duty)};
}

/// Update the cache only from valid fresh signals; mark stale output disconnected.
inline MotorInputs UpdateSnapshot(MotorInputs& cache, Freshness& freshness, const Sample& sample,
                                  double ratio, Freshness::Time now) {
    if (freshness.Accept(sample, now)) {
        const double turns = sample.turns.Get() / ratio;
        const double tps = sample.rpm.Get() / (60.0 * ratio);
        const double duty = sample.duty.Get();
        const double busVolts = sample.busVolts.Get();
        const double amps = sample.outputAmps.Get();
        const double tempC = sample.tempC.Get();
        if (std::isfinite(turns) && std::isfinite(tps) && std::isfinite(duty) && std::abs(duty) <= 1.0 &&
            std::isfinite(busVolts) && busVolts >= 0 && std::isfinite(amps) && std::isfinite(tempC)) {
            cache = {wpi::units::turn_t{turns}, wpi::units::turns_per_second_t{tps},
                     wpi::units::volt_t{duty * busVolts}, EstimateSupply(amps, duty),
                     wpi::units::celsius_t{tempC}, true};
            return cache;
        }
    }
    auto out = cache;
    out.connected = false;
    return out;
}

/// Brushless SPARK group with motor-side current limiting, not a supply cap.
template <typename Spark, typename Config>
class SparkMotorIO final : public MotorIO {
    using ControlType = ::rev::spark::SparkLowLevel::ControlType;
    using ClosedLoopSlot = ::rev::spark::ClosedLoopSlot;
    struct ValidatedConfig {};

public:
    // supplyCurrentLimit is validated but not enforced by SPARK hardware.
    /// Use distinct IDs on one CAN bus; startup configuration is persisted.
    explicit SparkMotorIO(wpi::CANPort port, int deviceId, MotorConfig config,
                          std::vector<MotorFollower> group = {})
        : ratio{config.gearRatio}, settingsCache{config} {
        ValidateFollowers(deviceId, group, 62);
        const auto settings = BuildConfiguration(config);
        Initialize(port, deviceId, settings);
        for (auto f : group) {
            if (!configured) break;
            auto& child = followers.emplace_back(new SparkMotorIO(ValidatedConfig{}, port, f.deviceId,
                                                                  settings, {deviceId, f.opposed}));
            if (!child->configured) { configured = false; Disable(); }
        }
    }

    /// Borrow the controller encoder only while the SPARK adapter lives.
    ::rev::spark::SparkAbsoluteEncoder& GetAbsoluteEncoder() { return motor.value().GetAbsoluteEncoder(); }

    /// Request live position and velocity gains where supported, without persisting to flash.
    void UpdateGains(const PositionGains& p, const VelocityGains& v) override {
        try {
            auto next = settingsCache;
            if (!next.ReplaceGains(p, v) || !configured) return;
            Config config;
            PopulateConfig(config, BuildConfiguration(next));
            if (motor->Configure(config, ::rev::ResetMode::kNoResetSafeParameters,
                                 ::rev::PersistMode::kNoPersistParameters) != ::rev::REVLibError::kOk) {
                configured = false;
                throw std::runtime_error{"SPARK gain update failed"};
            }
            settingsCache = next;
        } catch (...) { Disable(); throw; }
    }

    /// Keep a single owner; copying is disabled.
    SparkMotorIO(const SparkMotorIO&) = delete;
    /// Keep a single owner; copying is disabled.
    SparkMotorIO& operator=(const SparkMotorIO&) = delete;
    /// Keep a single owner; moving is disabled.
    SparkMotorIO(SparkMotorIO&&) = delete;
    /// Keep a single owner; moving is disabled.
    SparkMotorIO& operator=(SparkMotorIO&&) = delete;

    /// Return output settings including the optional mechanism thermal limit.
    MotorConfig GetMotorConfig() const override { return settingsCache; }
    /// Read leader feedback and estimated group supply amps; check connected before use.
    void UpdateInputs(MotorInputs& out) const override {
        if (!configured) {
            out = cache;
            out.connected = false;
            return;
        }
        const auto& encoder = motor->GetEncoder();
        const Sample sample{encoder.GetPosition(), encoder.GetVelocity(), motor->GetAppliedOutput(),
                            motor->GetBusVoltage(), motor->GetOutputCurrent(), motor->GetMotorTemperature()};
        out = UpdateSnapshot(cache, freshness, sample, ratio, std::chrono::steady_clock::now());
        for (const auto& child : followers) {
            MotorInputs follower;
            child->UpdateInputs(follower);
            out.connected &= follower.connected;
            if (follower.connected) out.currentDraw += follower.currentDraw;
        }
    }

    /// Request a finite open-loop voltage in volts.
    void SetVoltage(wpi::units::volt_t voltage) override {
        Send([&] { return Checked(voltage.value()); }, ControlType::kVoltage, ClosedLoopSlot::kSlot0);
    }

    /// Request a finite position in output turns.
    void SetPosition(wpi::units::turn_t target) override {
        Send([&] { return RotorTurns(target, ratio); }, ControlType::kPosition, ClosedLoopSlot::kSlot0);
    }

    /// Request a finite output speed in turns/s.
    void SetVelocity(wpi::units::turns_per_second_t target) override {
        Send([&] { return RotorRPM(target, ratio); }, ControlType::kVelocity, ClosedLoopSlot::kSlot1);
    }

    /// Cancel active motor output.
    void Disable() override {
        if (motor) {
            motor->Disable();
        }
    }

private:
    SparkMotorIO(ValidatedConfig, wpi::CANPort port, int deviceId, const Settings& settings,
                 MotorFollower leader) : ratio{settings.ratio} {
        Initialize(port, deviceId, settings, leader);
    }

    void Initialize(wpi::CANPort port, int deviceId, const Settings& settings,
                    std::optional<MotorFollower> leader = {}) {
        try {
            Config config;
            PopulateConfig(config, settings);
            if (leader) config.Follow(leader->deviceId, leader->opposed);
            motor.emplace(port, deviceId, ::rev::spark::SparkLowLevel::MotorType::kBrushless);
            auto status = motor->SetCANTimeout(50);
            if (status == ::rev::REVLibError::kOk) {
                // Persist once at startup so a controller reboot retains the safety settings.
                status = motor->Configure(config, ::rev::ResetMode::kResetSafeParameters,
                                          ::rev::PersistMode::kPersistParameters);
            }
            if (status == ::rev::REVLibError::kOk) {
                configured = true;
                return;
            }
            FailInitialization(deviceId, std::format("REV status {}", static_cast<int>(status)));
        } catch (const std::exception& error) {
            FailInitialization(deviceId, error.what());
        } catch (...) {
            FailInitialization(deviceId, "unknown vendor exception");
        }
    }

    void FailInitialization(int deviceId, std::string_view reason) {
        try {
            Disable();
        } catch (...) {
            // The controller may be unreachable; commands remain suppressed.
        }
        constexpr auto model = std::is_same_v<Config, ::rev::spark::SparkFlexConfig> ? "Flex" : "MAX";
        wpi::DataLogManager::Log(std::format("ChargerLib: SPARK {} {} initialization failed: {}; output suppressed",
                                             model, deviceId, reason));
    }

    void Send(auto convert, ControlType mode, ClosedLoopSlot slot) {
        try {
            const double target = convert();
            if (configured && motor->GetClosedLoopController().SetSetpoint(target, mode, slot) != ::rev::REVLibError::kOk) {
                Disable();
            }
        } catch (...) {
            Disable();
            throw;
        }
    }

    const double ratio;
    MotorConfig settingsCache;
    std::vector<std::unique_ptr<SparkMotorIO>> followers;
    mutable std::optional<Spark> motor;  // REV's encoder accessor is not const.
    bool configured = false;
    mutable MotorInputs cache;
    mutable Freshness freshness;
};

}  // namespace detail

/// Brushless SPARK Flex controller group.
using SparkFlexMotorIO = detail::SparkMotorIO<::rev::spark::SparkFlex, ::rev::spark::SparkFlexConfig>;
/// Brushless SPARK MAX controller group.
using SparkMaxMotorIO = detail::SparkMotorIO<::rev::spark::SparkMax, ::rev::spark::SparkMaxConfig>;

}  // namespace chargerlib::rev