#pragma once

#include <array>
#include <memory>
#include "wpi/units/time.hpp"
#include <optional>
#include <string_view>
#include "chargerlib/core/GyroIO.hpp"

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
    TelemetryManager();
    TelemetryManager(const TelemetryManager&) = delete;
    TelemetryManager& operator=(const TelemetryManager&) = delete;
    ~TelemetryManager();

    // No port skips power distribution and uses CAN_S0 for diagnostics.
    void Start(std::optional<wpi::CANPort> port);
    // Injected sinks must outlive this manager. Does not start global DS logging.
    void Start(std::optional<wpi::CANPort> port, wpi::log::DataLog& log,
               wpi::nt::NetworkTableInstance instance, BuildInfo build = BuildInfo::Current());
    void Update();
    // Push fresh samples each cycle. Missing samples never retain healthy status.
    struct SystemInputs {
        std::optional<GyroInputs> imu{};
        std::string_view networkStatus{};
        std::optional<double> canFramesPerSecond{};
    };
    void Update(const SystemInputs& system);
    void SetLoopThreshold(wpi::units::second_t threshold);
    bool LoopAlertActive() const;
    void LogConsole(std::string_view message);
    // Call before shutting down the sinks. Safe to repeat or follow with Start().
    void Close();

private:
    struct Diagnostics;
    std::unique_ptr<Diagnostics> diagnostics;
    wpi::units::second_t loopThreshold{0.025};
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