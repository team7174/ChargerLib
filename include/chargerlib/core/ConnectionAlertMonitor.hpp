#pragma once

#include <map>
#include <stdexcept>
#include <string>
#include <string_view>

#include "wpi/util/Alert.hpp"

namespace chargerlib {
// Use stable device names. Entries own their names and persist between polls.
/// Tracks a separate persistent disconnect alert for each device name.
class ConnectionAlertMonitor {
public:
    /// Start with no tracked devices.
    ConnectionAlertMonitor() = default;
    /// Keep a single owner; copying is disabled.
    ConnectionAlertMonitor(const ConnectionAlertMonitor&) = delete;
    /// Keep a single owner; copying is disabled.
    ConnectionAlertMonitor& operator=(const ConnectionAlertMonitor&) = delete;
    /// Clear outstanding alerts before releasing them.
    ~ConnectionAlertMonitor() {
        for (auto& entry : alerts) entry.second.Set(false);
    }

    /// Report health every cycle using a stable nonempty name, including on recovery.
    void Update(std::string_view name, bool connected) {
        if (name.empty() || name.find('\0') != name.npos)
            throw std::invalid_argument{"A connection alert requires a device name"};
        auto entry = alerts.find(name);
        if (entry == alerts.end()) {
            // Alpha 8's yellow warning level is MEDIUM.
            entry = alerts.try_emplace(std::string{name}, "ChargerLib", name,
                std::string{name} + " disconnected", wpi::util::Alert::Level::MEDIUM).first;
        }
        entry->second.Set(!connected);
    }
    /// Return false for an unknown device or an inactive warning.
    bool IsActive(std::string_view name) const {
        const auto entry = alerts.find(name);
        return entry != alerts.end() && entry->second.Get();
    }

private:
    std::map<std::string, wpi::util::Alert, std::less<>> alerts;
};
}  // namespace chargerlib