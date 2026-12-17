#pragma once
// Native CTRE CANcoder and WCP ThroughBore Encoder Powered by CANcoder (WCP-1655).

#include <cmath>
#include <stdexcept>

#include "chargerlib/core/AbsoluteEncoderIO.hpp"
#include "chargerlib/vendors/ctre/detail/ConnectedSample.hpp"
#include "ctre/phoenix6/CANBus.hpp"
#include "ctre/phoenix6/CANcoder.hpp"
#include "ctre/phoenix6/StatusSignal.hpp"
#include "wpi/system/DataLogManager.hpp"

namespace chargerlib::ctre {

struct CANcoderConfig {
    wpi::units::turn_t magnetOffset{};  // Phoenix magnet offset, added by the sensor.
    bool inverted = false;
};

class CANcoderIO final : public AbsoluteEncoderIO {
public:
    CANcoderIO(int deviceId, ::ctre::phoenix6::CANBus bus, CANcoderConfig config = {})
        : CANcoderIO{BuildConfiguration(config), deviceId, bus} {}
    CANcoderIO(const CANcoderIO&) = delete;
    CANcoderIO& operator=(const CANcoderIO&) = delete;

    static ::ctre::phoenix6::configs::MagnetSensorConfigs BuildConfiguration(const CANcoderConfig& config) {
        const double offset = config.magnetOffset.value();
        if (!std::isfinite(offset) || std::abs(offset) > 1.0) {
            throw std::invalid_argument{"CANcoder magnet offset must be in [-1, 1] turns"};
        }
        using ::ctre::phoenix6::signals::SensorDirectionValue;
        ::ctre::phoenix6::configs::MagnetSensorConfigs result;
        result.MagnetOffset = config.magnetOffset;
        result.SensorDirection = config.inverted ? SensorDirectionValue::Clockwise_Positive :
                                                   SensorDirectionValue::CounterClockwise_Positive;
        result.AbsoluteSensorDiscontinuityPoint = wpi::units::turn_t{1};
        return result;
    }

    void UpdateInputs(AbsoluteEncoderInputs& out) const override {
        using ::ctre::phoenix6::BaseStatusSignal;
        out = sample.Poll(configured, [&] {
            return BaseStatusSignal::RefreshAll(false, position, velocity).IsOK() &&
                   BaseStatusSignal::IsAllGood(position, velocity) &&
                   detail::Fresh(position) && detail::Fresh(velocity) && detail::FiniteSignals(position, velocity);
        }, [&] {
            return AbsoluteEncoderInputs{position.GetValue(), velocity.GetValue()};
        });
    }

private:
    CANcoderIO(const ::ctre::phoenix6::configs::MagnetSensorConfigs& config,
               int deviceId, ::ctre::phoenix6::CANBus bus)
        : sensor{deviceId, bus},
          configured{sensor.GetConfigurator().Apply(config, wpi::units::second_t{0.1}).IsOK()} {
        if (!configured) wpi::DataLogManager::Log("ChargerLib: CANcoder configuration failed");
    }

    ::ctre::phoenix6::hardware::CANcoder sensor;
    const bool configured;
    decltype(sensor.GetAbsolutePosition(false)) position = sensor.GetAbsolutePosition(false);
    decltype(sensor.GetVelocity(false)) velocity = sensor.GetVelocity(false);
    mutable detail::ConnectedSample<AbsoluteEncoderInputs> sample;
};

}  // namespace chargerlib::ctre