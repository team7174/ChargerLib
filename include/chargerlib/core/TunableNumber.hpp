#pragma once

#include <cmath>
#include <optional>
#include <stdexcept>
#include <string_view>

#include "wpi/tunables/Tunables.hpp"

namespace chargerlib {
// Construct after RobotBase installs the backend. Disabled means no publisher.
class TunableNumber {
public:
    explicit TunableNumber(std::string_view key, double initial, bool tuningEnabled = false)
        : fallback{initial} {
        if (!std::isfinite(initial) || key.empty() || key.find('\0') != key.npos ||
            key.ends_with('/') || key.find("//") != key.npos) {
            throw std::invalid_argument{"TunableNumber requires a valid name and finite default"};
        }
        if (tuningEnabled && !wpi::tunables::Publish(key, live.emplace(initial))) live.reset();
    }
    TunableNumber(const TunableNumber&) = delete;
    TunableNumber& operator=(const TunableNumber&) = delete;

    bool HasChanged() {
        if (!live) return false;
        const double value = Get();
        if (previous == value) return false;
        previous = value;
        return true;
    }
    bool IsEnabled() const { return live.has_value(); }
    double Get() const {
        const double value = live ? static_cast<double>(*live) : fallback;
        return std::isfinite(value) ? value : fallback;
    }

private:
    double fallback;
    std::optional<double> previous;
    std::optional<wpi::tunables::Tunable<double>> live;
};
}  // namespace chargerlib