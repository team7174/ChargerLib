#pragma once

#include <cmath>
#include <format>
#include <stdexcept>

#include "chargerlib/core/MotorIO.hpp"
#include "ctre/phoenix6/CANBus.hpp"
#include "ctre/phoenix6/StatusSignal.hpp"
#include "ctre/phoenix6/TalonFX.hpp"
#include "ctre/phoenix6/controls/PositionVoltage.hpp"
#include "ctre/phoenix6/controls/VelocityVoltage.hpp"
#include "ctre/phoenix6/controls/VoltageOut.hpp"
#include "wpi/system/DataLogManager.hpp"

namespace chargerlib::ctre {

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
        if (configured && status.IsOK() && BaseStatusSignal::IsAllGood(position, velocity, voltage, current, temperature)) {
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
            motor.SetControl(::ctre::phoenix6::controls::VoltageOut{voltageTarget});
        }
    }

    void SetPosition(wpi::units::turn_t target) override {
        RequireFinite(target.value());
        if (configured) {
            motor.SetControl(::ctre::phoenix6::controls::PositionVoltage{target}.WithSlot(0));
        }
    }

    void SetVelocity(wpi::units::turns_per_second_t target) override {
        RequireFinite(target.value());
        if (configured) {
            motor.SetControl(::ctre::phoenix6::controls::VelocityVoltage{target}.WithSlot(1));
        }
    }

    void Disable() override { motor.Disable(); }

private:
    TalonFXMotorIO(const TalonConfig& config, int deviceId, ::ctre::phoenix6::CANBus bus)
        : motor{deviceId, bus} {
        configured = motor.GetConfigurator().Apply(config, wpi::units::second_t{0.1}).IsOK();
        if (!configured) {
            motor.Disable();
            wpi::DataLogManager::Log(std::format("ChargerLib: TalonFX {} configuration failed; output disabled", deviceId));
        }
    }

    static void RequireFinite(double value) {
        if (!std::isfinite(value)) {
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
};

}  // namespace chargerlib::ctre