#pragma once

#include <map>
#include <stdexcept>
#include <string>
#include <string_view>

#include "wpi/util/Alert.hpp"

namespace chargerlib {
// Use stable device names. Entries own their names and persist between polls.
class ConnectionAlertMonitor {
public:
    ConnectionAlertMonitor() = default;
    ConnectionAlertMonitor(const ConnectionAlertMonitor&) = delete;
    ConnectionAlertMonitor& operator=(const ConnectionAlertMonitor&) = delete;
    ~ConnectionAlertMonitor() {
        for (auto& entry : alerts) entry.second.Set(false);
    }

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
    bool IsActive(std::string_view name) const {
        const auto entry = alerts.find(name);
        return entry != alerts.end() && entry->second.Get();
    }

private:
    std::map<std::string, wpi::util::Alert, std::less<>> alerts;
};
}  // namespace chargerlib