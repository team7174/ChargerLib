#pragma once

#include <array>
#include <memory>
#include "wpi/units/time.hpp"
#include <optional>
#include <string_view>
#include "chargerlib/core/GyroIO.hpp"
#include "chargerlib/core/CanBusMonitor.hpp"
#include "chargerlib/core/RadioStatusPoller.hpp"
#include "wpi/units/current.hpp"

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

/// Robot-wide diagnostics and build metadata for NetworkTables and DataLog.
class TelemetryManager {
public:
    /// Construct before starting telemetry.
    TelemetryManager();
    /// Keep a single owner; copying is disabled.
    TelemetryManager(const TelemetryManager&) = delete;
    /// Keep a single owner; copying is disabled.
    TelemetryManager& operator=(const TelemetryManager&) = delete;
    /// Release owned telemetry resources before sink shutdown.
    ~TelemetryManager();

    // No port skips power distribution and uses CAN_S0 for diagnostics.
    /// Start default logging; nullopt skips power distribution but not battery sampling.
    void Start(std::optional<wpi::CANPort> port);
    // Injected sinks must outlive this manager. Does not start global DS logging.
    /// Use longer-lived injected sinks without starting global driver station logging.
    void Start(std::optional<wpi::CANPort> port, wpi::log::DataLog& log,
               wpi::nt::NetworkTableInstance instance, BuildInfo build = BuildInfo::Current());
    /// Sample robot diagnostics without optional host data.
    void Update();
    // Push fresh samples each cycle. Missing samples never retain healthy status.
    /// Per-cycle host measurements; missing samples do not retain healthy status.
    struct SystemInputs {
        std::optional<GyroInputs> imu{};
        std::string_view networkStatus{};
        std::optional<double> canFramesPerSecond{};
        CanBusMonitor::Overrides canBuses{};
        std::optional<wpi::units::ampere_t> totalCurrent{};
        std::optional<RadioStatus> radio{};
    };
    /// Include fresh host data in this cycle of diagnostics.
    void Update(const SystemInputs& system);
    /// Set the loop time budget in seconds.
    void SetLoopThreshold(wpi::units::second_t threshold);
    /// Report whether the loop overrun alert is active.
    bool LoopAlertActive() const;
    /// Record a timestamped message while logging is active.
    void LogConsole(std::string_view message);
    // Call before shutting down the sinks. Safe to repeat or follow with Start().
    /// Release entries and publishers without stopping the shared log; safe to repeat.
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