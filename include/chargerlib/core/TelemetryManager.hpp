#pragma once

#include <optional>

#include "wpi/datalog/DataLog.hpp"
#include "wpi/hardware/bus/CANPort.hpp"
#include "wpi/hardware/power/PowerDistribution.hpp"

namespace chargerlib {

class TelemetryManager {
public:
    // No port means match and controller logging only.
    void Start(std::optional<wpi::CANPort> port);
    void Update();

private:
    bool started = false;
    std::optional<wpi::PowerDistribution> power;
    int channelCount = 0;
    wpi::log::DoubleLogEntry matchTime;
    wpi::log::DoubleLogEntry batteryVolts;
    wpi::log::BooleanLogEntry disabled;
    wpi::log::DoubleArrayLogEntry channelAmps;
};

}  // namespace chargerlib