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

namespace chargerlib {

void TelemetryManager::Start(std::optional<wpi::CANPort> port) {
    if (started) {
        return;
    }
    wpi::DataLogManager::Start();
    auto& log = wpi::DataLogManager::GetLog();
    wpi::DriverStation::StartDataLog(log, true);
    matchTime = wpi::log::DoubleLogEntry{log, "/ChargerLib/Match/TimeSeconds"};
    batteryVolts = wpi::log::DoubleLogEntry{log, "/ChargerLib/Power/BatteryVolts"};
    disabled = wpi::log::BooleanLogEntry{log, "/ChargerLib/Robot/Disabled"};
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
        channelAmps = wpi::log::DoubleArrayLogEntry{log, "/ChargerLib/Power/ChannelAmps"};
    } catch (const std::exception& error) {
        power.reset();
        wpi::DataLogManager::Log(std::format("ChargerLib: power logging unavailable: {}", error.what()));
    }
}

void TelemetryManager::Update() {
    if (!started) {
        return;
    }
    matchTime.Append(wpi::MatchState::GetMatchTime().value());
    disabled.Append(wpi::RobotState::IsDisabled());
    batteryVolts.Append(wpi::RobotController::GetBatteryVoltage().value());
    if (power) {
        const auto currents = power->GetAllCurrents();
        if (currents.size() == static_cast<std::size_t>(channelCount) &&
            std::ranges::all_of(currents, [](double current) { return std::isfinite(current) && current >= 0.0; })) {
            channelAmps.Append(currents);
        }
    }
}

}  // namespace chargerlib