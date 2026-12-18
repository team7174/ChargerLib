#pragma once

#include <cmath>
#include <memory>
#include "ctre/phoenix6/controls/Follower.hpp"
#include <chrono>
#include <format>
#include <stdexcept>

#include "chargerlib/core/MotorIO.hpp"
#include "chargerlib/vendors/ctre/detail/ConnectedSample.hpp"
#include "ctre/phoenix6/CANBus.hpp"
#include "ctre/phoenix6/StatusSignal.hpp"
#include "ctre/phoenix6/TalonFX.hpp"
#include "ctre/phoenix6/controls/PositionVoltage.hpp"
#include "ctre/phoenix6/controls/VelocityVoltage.hpp"
#include "ctre/phoenix6/controls/VoltageOut.hpp"
#include "wpi/system/DataLogManager.hpp"

namespace chargerlib::ctre {

namespace detail {
/// Latches failed control requests until the next health check.
class ControlHealth {
public:
    /// On failure disable immediately and rate-limit reporting to once per second.
    void Record(bool ok, auto disable, auto report, std::chrono::steady_clock::time_point now) {
        if (ok) return;
        failed = true;
        disable();
        if (now >= nextReport) {
            nextReport = now + std::chrono::seconds{1};
            report();
        }
    }
    // Force at least one disconnected cycle so mechanisms discard the command.
    /// Return and clear the failure so feedback can flag a disconnected cycle.
    bool ConsumeFailure() { return std::exchange(failed, false); }
    /// Inspect the failure without clearing it.
    bool Failed() const { return failed; }
private:
    bool failed = false;
    std::chrono::steady_clock::time_point nextReport{};
};
}  // namespace detail

/// Phoenix group controller for Talon FX and FXS in mechanism units.
template<class Hardware, class TalonConfig>
class BasicTalonMotorIO final : public MotorIO {
    using Arrangement = ::ctre::phoenix6::signals::MotorArrangementValue;
public:
    /// Use distinct CAN IDs on one bus and specify the actual motor arrangement for FXS.
    BasicTalonMotorIO(int deviceId, ::ctre::phoenix6::CANBus bus, MotorConfig config,
                      std::vector<MotorFollower> group = {}, Arrangement arrangement = Arrangement::Disabled)
        : BasicTalonMotorIO{BuildConfiguration(config, arrangement), deviceId, bus,
                            config, group} {}

    /// Map output gearing, current limits and gains into Phoenix configuration.
    static TalonConfig BuildConfiguration(const MotorConfig& config, Arrangement arrangement = Arrangement::Disabled) {
        using namespace ::ctre::phoenix6::signals;
        config.Validate();
        if (config.supplyCurrentLimit.value() > 800.0 || config.statorCurrentLimit.value() > 800.0) {
            throw std::invalid_argument{"TalonFX current limits must be at most 800 A"};
        }
        TalonConfig result;
        if constexpr (requires { result.ExternalFeedback; }) {
            if (arrangement == Arrangement::Disabled || arrangement == Arrangement{})
                throw std::invalid_argument{"Specify FXS motor type"};
            result.Commutation.MotorArrangement = arrangement;
            result.ExternalFeedback.SensorToMechanismRatio = config.gearRatio;
        } else {
            result.Feedback.SensorToMechanismRatio = config.gearRatio;
        }
        result.MotorOutput.Inverted = config.inverted ? InvertedValue::Clockwise_Positive :
                                                       InvertedValue::CounterClockwise_Positive;
        result.MotorOutput.NeutralMode = config.brakeMode ? NeutralModeValue::Brake : NeutralModeValue::Coast;
        result.OpenLoopRamps.VoltageOpenLoopRampPeriod = config.openLoopRampPeriod;
        result.OpenLoopRamps.DutyCycleOpenLoopRampPeriod = config.openLoopRampPeriod;
        result.ClosedLoopRamps.VoltageClosedLoopRampPeriod = config.closedLoopRampPeriod;
        result.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod = config.closedLoopRampPeriod;
        result.CurrentLimits.SupplyCurrentLimit = config.supplyCurrentLimit;
        result.CurrentLimits.SupplyCurrentLimitEnable = true;
        result.CurrentLimits.SupplyCurrentLowerTime = wpi::units::second_t{0};
        result.CurrentLimits.StatorCurrentLimit = config.statorCurrentLimit;
        result.CurrentLimits.StatorCurrentLimitEnable = true;
        const auto copyGains = [](auto& slot, const auto& gains) {
            slot.kP = gains.kP.value();
            slot.kI = gains.kI.value();
            slot.kD = gains.kD.value();
            slot.kS = gains.kS.value();
            slot.kV = gains.kV.value();
            slot.kA = gains.kA.value();
        };
        copyGains(result.Slot0, config.position);
        copyGains(result.Slot1, config.velocity);
        result.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue::UseClosedLoopSign;
        return result;
    }

    /// Return output settings including the optional mechanism thermal limit.
    MotorConfig GetMotorConfig() const override { return settings; }
    /// Read leader feedback and group supply amps; stale members invalidate the group.
    void UpdateInputs(MotorInputs& out) const override {
        using ::ctre::phoenix6::BaseStatusSignal;
        const auto status = BaseStatusSignal::RefreshAll(false, position, velocity, voltage, current, temperature);
        if (!health.ConsumeFailure() && configured && status.IsOK() &&
            BaseStatusSignal::IsAllGood(position, velocity, voltage, current, temperature) &&
            detail::Fresh(position) && detail::Fresh(velocity) && detail::Fresh(voltage) &&
            detail::Fresh(current) && detail::Fresh(temperature, 1.0) &&
            detail::FiniteSignals(position, velocity, voltage, current, temperature)) {
            inputs = {position.GetValue(), velocity.GetValue(), voltage.GetValue(), current.GetValue(),
                      temperature.GetValue(), true};
        } else {
            inputs.connected = false;
        }
        out = inputs;
        for (auto& device : followers) {
            auto& amps = device->GetSupplyCurrent(false);
            if (!amps.Refresh().GetStatus().IsOK() || !detail::Fresh(amps) || !detail::FiniteSignals(amps))
                out.connected = false;
            else out.currentDraw += amps.GetValue();
        }
    }

    /// Request live position and velocity gains where supported, without persisting to flash.
    void UpdateGains(const PositionGains& p, const VelocityGains& v) override {
        try {
            if (!settings.ReplaceGains(p, v) || !configured) return;
            const auto slots = BuildConfiguration(settings, motorType);
            auto& cfg = motor.GetConfigurator();
            configured = cfg.Apply(slots.Slot0).IsOK() && cfg.Apply(slots.Slot1).IsOK();
            if (!configured) throw std::runtime_error{"Talon gain update failed"};
        } catch (...) { Disable(); throw; }
    }

    /// Request a finite open-loop voltage in volts.
    void SetVoltage(wpi::units::volt_t voltageTarget) override {
        RequireFinite(voltageTarget.value());
        if (configured) {
            Send(::ctre::phoenix6::controls::VoltageOut{voltageTarget});
        }
    }

    /// Request a finite position in output turns.
    void SetPosition(wpi::units::turn_t target) override {
        RequireFinite(target.value());
        if (configured) {
            Send(::ctre::phoenix6::controls::PositionVoltage{target}.WithSlot(0));
        }
    }

    /// Request a finite output speed in turns/s.
    void SetVelocity(wpi::units::turns_per_second_t target) override {
        RequireFinite(target.value());
        if (configured) {
            Send(::ctre::phoenix6::controls::VelocityVoltage{target}.WithSlot(1));
        }
    }

    /// Cancel active motor output.
    void Disable() override { motor.Disable(); }
    /// Check for an unconsumed control failure.
    bool HasControlFailure() const { return health.Failed(); }

private:
    BasicTalonMotorIO(const TalonConfig& config, int deviceId, ::ctre::phoenix6::CANBus bus,
                      MotorConfig initial, const std::vector<MotorFollower>& group)
        : settings{initial}, motor{deviceId, bus} {
        ValidateFollowers(deviceId, group, 62);
        if constexpr (requires { config.Commutation; }) motorType = config.Commutation.MotorArrangement;
        configured = motor.GetConfigurator().Apply(config, wpi::units::second_t{0.1}).IsOK();
        using Alignment = ::ctre::phoenix6::signals::MotorAlignmentValue;
        for (auto f : group) {
            auto& device = followers.emplace_back(std::make_unique<Hardware>(f.deviceId, bus));
            configured = configured && device->GetConfigurator().Apply(config).IsOK() &&
                device->SetControl(::ctre::phoenix6::controls::Follower{deviceId,
                    f.opposed ? Alignment::Opposed : Alignment::Aligned}).IsOK();
        }
        if (!configured) {
            motor.Disable();
            wpi::DataLogManager::Log(std::format("ChargerLib: TalonFX {} configuration failed; output disabled", deviceId));
        }
    }

    void Send(const auto& request) {
        if (health.Failed()) return;
        const auto status = motor.SetControl(request);
        health.Record(status.IsOK(), [this] { Disable(); }, [&] {
            wpi::DataLogManager::Log(std::format("ChargerLib: TalonFX {} control failed: {}",
                                               motor.GetDeviceID(), status.GetName()));
        }, std::chrono::steady_clock::now());
    }

    void RequireFinite(double value) {
        if (!std::isfinite(value)) {
            Disable();
            throw std::invalid_argument{"TalonFX setpoint must be finite"};
        }
    }

    MotorConfig settings;
    Arrangement motorType{};
    std::vector<std::unique_ptr<Hardware>> followers;
    Hardware motor;
    decltype(motor.GetPosition(false)) position = motor.GetPosition(false);
    decltype(motor.GetVelocity(false)) velocity = motor.GetVelocity(false);
    decltype(motor.GetMotorVoltage(false)) voltage = motor.GetMotorVoltage(false);
    decltype(motor.GetSupplyCurrent(false)) current = motor.GetSupplyCurrent(false);
    decltype(motor.GetDeviceTemp(false)) temperature = motor.GetDeviceTemp(false);
    bool configured = false;
    mutable MotorInputs inputs;
    mutable detail::ControlHealth health;
};

/// Talon FX group using integrated motor feedback.
using TalonFXMotorIO = BasicTalonMotorIO<::ctre::phoenix6::hardware::TalonFX,
                                       ::ctre::phoenix6::configs::TalonFXConfiguration>;
}  // namespace chargerlib::ctre