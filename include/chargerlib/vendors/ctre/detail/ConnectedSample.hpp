#pragma once

#include <cmath>
#include <utility>

namespace chargerlib::ctre::detail {

// Use Phoenix's timestamp domain, never compare it with NT or wall time.
inline bool Fresh(const auto& signal, double maxSeconds = 0.100) {
    const auto& stamp = signal.GetTimestamp();
    const double age = stamp.GetLatency().value();
    return stamp.IsValid() && age >= 0 && age <= maxSeconds;
}

inline bool FiniteSignals(const auto&... signals) {
    return (std::isfinite(signals.GetValue().value()) && ...);
}

// Read only after the whole batch succeeds. Do not reuse partially refreshed signals.
template <typename Inputs>
class ConnectedSample {
public:
    template <typename Refresh, typename Read>
    Inputs Poll(bool configured, Refresh&& refresh, Read&& read) {
        if (!configured || !std::forward<Refresh>(refresh)()) {
            auto disconnected = lastGood;
            disconnected.connected = false;
            return disconnected;
        }
        lastGood = std::forward<Read>(read)();
        lastGood.connected = true;
        return lastGood;
    }

private:
    Inputs lastGood{};
};

}  // namespace chargerlib::ctre::detail