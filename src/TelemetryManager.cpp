#include "chargerlib/core/TelemetryManager.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <format>

#include "wpi/driverstation/DriverStation.hpp"
#include "wpi/driverstation/MatchState.hpp"
#include "wpi/driverstation/RobotState.hpp"
#include "wpi/system/DataLogManager.hpp"
#include "wpi/system/RobotController.hpp"

#ifndef CHARGERLIB_GIT_SHA
#define CHARGERLIB_GIT_SHA "unknown"
#endif
#ifndef CHARGERLIB_GIT_BRANCH
#define CHARGERLIB_GIT_BRANCH "unknown"
#endif
#ifndef CHARGERLIB_GIT_DIRTY
#define CHARGERLIB_GIT_DIRTY "unknown"
#endif

namespace chargerlib {

BuildInfo BuildInfo::Current() {
#if defined(CHARGERLIB_BUILD_CONFIG)
    constexpr auto configuration = CHARGERLIB_BUILD_CONFIG;
#elif defined(_DEBUG)
    constexpr auto configuration = "Debug";
#elif defined(NDEBUG) || defined(_MSC_VER)
    constexpr auto configuration = "Release";
#elif defined(__OPTIMIZE__)
    // SystemCore GCC defines the same macros for -Og -g and -O2.
    constexpr auto configuration = "Optimized";
#else
    constexpr auto configuration = "Unoptimized";
#endif
#if defined(__linux__) && defined(__aarch64__)
    constexpr auto target = "Linux ARM64";
#elif defined(_WIN32)
    constexpr auto target = "Windows";
#elif defined(__APPLE__)
    constexpr auto target = "macOS";
#elif defined(__linux__)
    constexpr auto target = "Linux";
#else
    constexpr auto target = "unknown";
#endif
    return {CHARGERLIB_GIT_SHA, CHARGERLIB_GIT_BRANCH, CHARGERLIB_GIT_DIRTY,
            __DATE__ " " __TIME__, configuration, target};
}

void TelemetryManager::Start(std::optional<wpi::CANPort> port) {
    if (started) {
        return;
    }
    wpi::DataLogManager::Start();
    auto& log = wpi::DataLogManager::GetLog();
    wpi::DriverStation::StartDataLog(log, true);
    Start(port, log, wpi::nt::NetworkTableInstance::GetDefault());
}

void TelemetryManager::Start(std::optional<wpi::CANPort> port, wpi::log::DataLog& log,
                             wpi::nt::NetworkTableInstance instance, BuildInfo build) {
    if (started) return;
    constexpr auto timePath = "/ChargerLib/Match/TimeSeconds";
    constexpr auto voltsPath = "/ChargerLib/Power/BatteryVolts";
    constexpr auto disabledPath = "/ChargerLib/Robot/Disabled";
    matchTime = wpi::log::DoubleLogEntry{log, timePath};
    batteryVolts = wpi::log::DoubleLogEntry{log, voltsPath};
    disabled = wpi::log::BooleanLogEntry{log, disabledPath};
    timePublisher = instance.GetDoubleTopic(timePath).Publish();
    voltagePublisher = instance.GetDoubleTopic(voltsPath).Publish();
    disabledPublisher = instance.GetBooleanTopic(disabledPath).Publish();
    constexpr std::array names{"Commit", "Ref", "Dirty", "Timestamp", "Configuration", "Target"};
    const std::array values{build.commit, build.ref, build.dirty, build.timestamp, build.configuration, build.target};
    for (std::size_t i = 0; i < values.size(); ++i) {
        const auto path = std::format("/ChargerLib/Build/{}", names[i]);
        wpi::log::StringLogEntry entry{log, path};
        if (entry.GetIndex() != 0) {
            entry.Append(values[i]);
            entry.Finish();
        }
        metadata[i] = instance.GetStringTopic(path).Publish();
        metadata[i].Set(values[i]);
    }
    started = true;

    if (!port) {
        return;
    }
    try {
        power.emplace(*port);
        channelCount = power->GetNumChannels();
        if (channelCount <= 0) {
            power.reset();
            wpi::DataLogManager::Log("ChargerLib: power distribution reported no channels");
            return;
        }
        constexpr auto path = "/ChargerLib/Power/ChannelAmps";
        channelAmps = wpi::log::DoubleArrayLogEntry{log, path};
        currentPublisher = instance.GetDoubleArrayTopic(path).Publish();
    } catch (const std::exception& error) {
        power.reset();
        wpi::DataLogManager::Log(std::format("ChargerLib: power logging unavailable: {}", error.what()));
    }
}

void TelemetryManager::Close() {
    started = false;
    // Alpha 8 DataLogEntry move assignment finishes the previous registration
    // and clears its log pointer. Calling Finish() as well would double-release it.
    matchTime = {};
    batteryVolts = {};
    disabled = {};
    channelAmps = {};
    timePublisher = {};
    voltagePublisher = {};
    disabledPublisher = {};
    currentPublisher = {};
    metadata = {};
    power.reset();
    channelCount = 0;
}

void TelemetryManager::Update() {
    if (!started) {
        return;
    }
    const auto time = wpi::MatchState::GetMatchTime().value();
    const bool isDisabled = wpi::RobotState::IsDisabled();
    const auto volts = wpi::RobotController::GetBatteryVoltage().value();
    matchTime.Append(time);
    timePublisher.Set(time);
    disabled.Append(isDisabled);
    disabledPublisher.Set(isDisabled);
    batteryVolts.Append(volts);
    voltagePublisher.Set(volts);
    if (power) {
        const auto currents = power->GetAllCurrents();
        if (currents.size() == static_cast<std::size_t>(channelCount) &&
            std::ranges::all_of(currents, [](double current) { return std::isfinite(current) && current >= 0.0; })) {
            channelAmps.Append(currents);
            currentPublisher.Set(currents);
        }
    }
}

}  // namespace chargerlib