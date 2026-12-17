#pragma once

#include <cmath>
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
class ControlHealth {
public:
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
    bool ConsumeFailure() { return std::exchange(failed, false); }
    bool Failed() const { return failed; }
private:
    bool failed = false;
    std::chrono::steady_clock::time_point nextReport{};
};
}  // namespace detail

class TalonFXMotorIO final : public MotorIO {
    using TalonConfig = ::ctre::phoenix6::configs::TalonFXConfiguration;

public:
    TalonFXMotorIO(int deviceId, ::ctre::phoenix6::CANBus bus, MotorConfig config)
        : TalonFXMotorIO{BuildConfiguration(config), deviceId, bus} {}

    TalonFXMotorIO(const TalonFXMotorIO&) = delete;
    TalonFXMotorIO& operator=(const TalonFXMotorIO&) = delete;

    static TalonConfig BuildConfiguration(const MotorConfig& config) {
        using namespace ::ctre::phoenix6::signals;
        config.Validate();
        if (config.supplyCurrentLimit.value() > 800.0 || config.statorCurrentLimit.value() > 800.0) {
            throw std::invalid_argument{"TalonFX current limits must be at most 800 A"};
        }
        TalonConfig result;
        result.Feedback.SensorToMechanismRatio = config.gearRatio;
        result.MotorOutput.Inverted = config.inverted ? InvertedValue::Clockwise_Positive :
                                                       InvertedValue::CounterClockwise_Positive;
        result.MotorOutput.NeutralMode = config.brakeMode ? NeutralModeValue::Brake : NeutralModeValue::Coast;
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
    }

    void SetVoltage(wpi::units::volt_t voltageTarget) override {
        RequireFinite(voltageTarget.value());
        if (configured) {
            Send(::ctre::phoenix6::controls::VoltageOut{voltageTarget});
        }
    }

    void SetPosition(wpi::units::turn_t target) override {
        RequireFinite(target.value());
        if (configured) {
            Send(::ctre::phoenix6::controls::PositionVoltage{target}.WithSlot(0));
        }
    }

    void SetVelocity(wpi::units::turns_per_second_t target) override {
        RequireFinite(target.value());
        if (configured) {
            Send(::ctre::phoenix6::controls::VelocityVoltage{target}.WithSlot(1));
        }
    }

    void Disable() override { motor.Disable(); }
    bool HasControlFailure() const { return health.Failed(); }

private:
    TalonFXMotorIO(const TalonConfig& config, int deviceId, ::ctre::phoenix6::CANBus bus)
        : motor{deviceId, bus} {
        configured = motor.GetConfigurator().Apply(config, wpi::units::second_t{0.1}).IsOK();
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

    ::ctre::phoenix6::hardware::TalonFX motor;
    decltype(motor.GetPosition(false)) position = motor.GetPosition(false);
    decltype(motor.GetVelocity(false)) velocity = motor.GetVelocity(false);
    decltype(motor.GetMotorVoltage(false)) voltage = motor.GetMotorVoltage(false);
    decltype(motor.GetSupplyCurrent(false)) current = motor.GetSupplyCurrent(false);
    decltype(motor.GetDeviceTemp(false)) temperature = motor.GetDeviceTemp(false);
    bool configured = false;
    mutable MotorInputs inputs;
    mutable detail::ControlHealth health;
};

}  // namespace chargerlib::ctre