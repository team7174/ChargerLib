#pragma once
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include "wpi/util/Alert.hpp"

namespace chargerlib {
/// Last completed HTTP attempt, not a wire struct. Missing rates are -1.
struct RadioStatus {
    bool available = false, linked = false, badLink = false;
    std::string mode, ssid;
    double channel = -1, rssi = -200, snr = -200, txMbps = -1, rxMbps = -1;
};

/// VH-109 poller. Pass Latest() to TelemetryManager::SystemInputs::radio.
class RadioStatusPoller {
public:
    using Fetch = std::function<std::optional<std::string>()>;
    /// Empty URL uses the controller team number. Injected fetches must be bounded.
    explicit RadioStatusPoller(std::string url = {}, Fetch fetch = {});
    /// Start one interruptible 1 Hz worker. Destruction stops and joins it.
    void Start();
    /// Synchronous sample for offline tests only; do not call alongside Start().
    void PollOnce();
    /// Copy without waiting on HTTP.
    RadioStatus Latest() const;
    /// Three consecutive failed or degraded samples trigger a warning.
    bool AlertActive() const;
private:
    Fetch fetch;
    mutable std::mutex mutex;
    RadioStatus latest;
    int failures = 0;
    wpi::util::Alert alert{"ChargerLib", "Radio", "Radio unavailable or poor link", wpi::util::Alert::Level::MEDIUM};
    std::jthread worker;
};
}