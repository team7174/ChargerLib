#pragma once

#include <array>
#include <optional>

#include "chargerlib/core/BuildInfo.hpp"
#include "wpi/datalog/DataLog.hpp"
#include "wpi/nt/BooleanTopic.hpp"
#include "wpi/nt/DoubleArrayTopic.hpp"
#include "wpi/nt/DoubleTopic.hpp"
#include "wpi/nt/NetworkTableInstance.hpp"
#include "wpi/nt/StringTopic.hpp"
#include "wpi/hardware/bus/CANPort.hpp"
#include "wpi/hardware/power/PowerDistribution.hpp"

namespace chargerlib {

class TelemetryManager {
public:
    TelemetryManager() = default;
    TelemetryManager(const TelemetryManager&) = delete;
    TelemetryManager& operator=(const TelemetryManager&) = delete;
    ~TelemetryManager() { Close(); }

    // No port means match and controller logging only.
    void Start(std::optional<wpi::CANPort> port);
    // Injected sinks must outlive this manager. Does not start global DS logging.
    void Start(std::optional<wpi::CANPort> port, wpi::log::DataLog& log,
               wpi::nt::NetworkTableInstance instance, BuildInfo build = BuildInfo::Current());
    void Update();
    // Call before shutting down the sinks. Safe to repeat or follow with Start().
    void Close();

private:
    bool started = false;
    std::optional<wpi::PowerDistribution> power;
    int channelCount = 0;
    wpi::log::DoubleLogEntry matchTime;
    wpi::log::DoubleLogEntry batteryVolts;
    wpi::log::BooleanLogEntry disabled;
    wpi::log::DoubleArrayLogEntry channelAmps;
    wpi::nt::DoublePublisher timePublisher, voltagePublisher;
    wpi::nt::BooleanPublisher disabledPublisher;
    wpi::nt::DoubleArrayPublisher currentPublisher;
    std::array<wpi::nt::StringPublisher, 6> metadata;
};

}  // namespace chargerlib