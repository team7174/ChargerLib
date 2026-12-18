#pragma once

#include <cmath>
#include <stdexcept>

#include "chargerlib/core/DistanceSensorIO.hpp"
#include "chargerlib/vendors/ctre/detail/ConnectedSample.hpp"
#include "ctre/phoenix6/CANBus.hpp"
#include "ctre/phoenix6/CANrange.hpp"
#include "ctre/phoenix6/StatusSignal.hpp"
#include "wpi/system/DataLogManager.hpp"

namespace chargerlib::ctre {

/// Proximity settings for CANrange detection.
struct CANrangeConfig {
    wpi::units::meter_t proximityThreshold{0.4};
    wpi::units::meter_t proximityHysteresis{0.01};
};

/// Reads CANrange distance in meters, detection and signal strength.
class CANrangeDistanceIO final : public DistanceSensorIO {
public:
    /// Configure the selected sensor on its CAN bus.
    CANrangeDistanceIO(int deviceId, ::ctre::phoenix6::CANBus bus, CANrangeConfig config = {})
        : CANrangeDistanceIO{BuildConfiguration(config), deviceId, bus} {}
    /// Keep a single owner; copying is disabled.
    CANrangeDistanceIO(const CANrangeDistanceIO&) = delete;
    /// Keep a single owner; copying is disabled.
    CANrangeDistanceIO& operator=(const CANrangeDistanceIO&) = delete;

    /// Convert detection settings to Phoenix proximity parameters.
    static ::ctre::phoenix6::configs::ProximityParamsConfigs BuildConfiguration(const CANrangeConfig& config) {
        const auto valid = [](double value, double max) { return std::isfinite(value) && value >= 0 && value <= max; };
        if (!valid(config.proximityThreshold.value(), 4.0) || !valid(config.proximityHysteresis.value(), 1.0)) {
            throw std::invalid_argument{"Invalid CANrange proximity threshold or hysteresis"};
        }
        ::ctre::phoenix6::configs::ProximityParamsConfigs result;
        result.ProximityThreshold = config.proximityThreshold;
        result.ProximityHysteresis = config.proximityHysteresis;
        return result;
    }

    /// Fill the sensor snapshot; check connected before using the readings.
    void UpdateInputs(DistanceSensorInputs& out) const override {
        using ::ctre::phoenix6::BaseStatusSignal;
        out = sample.Poll(configured, [&] {
            return BaseStatusSignal::RefreshAll(false, distance, detected, strength).IsOK() &&
                   BaseStatusSignal::IsAllGood(distance, detected, strength) &&
                   detail::Fresh(distance) && detail::Fresh(detected) && detail::Fresh(strength) &&
                   detail::FiniteSignals(distance, strength);
        }, [&] {
            return DistanceSensorInputs{distance.GetValue(), detected.GetValue(), strength.GetValue().value()};
        });
    }

private:
    CANrangeDistanceIO(const ::ctre::phoenix6::configs::ProximityParamsConfigs& config,
                       int deviceId, ::ctre::phoenix6::CANBus bus)
        : sensor{deviceId, bus},
          configured{sensor.GetConfigurator().Apply(config, wpi::units::second_t{0.1}).IsOK()} {
        if (!configured) wpi::DataLogManager::Log("ChargerLib: CANrange configuration failed");
    }

    ::ctre::phoenix6::hardware::CANrange sensor;
    const bool configured;
    decltype(sensor.GetDistance(false)) distance = sensor.GetDistance(false);
    decltype(sensor.GetIsDetected(false)) detected = sensor.GetIsDetected(false);
    decltype(sensor.GetSignalStrength(false)) strength = sensor.GetSignalStrength(false);
    mutable detail::ConnectedSample<DistanceSensorInputs> sample;
};

}  // namespace chargerlib::ctre