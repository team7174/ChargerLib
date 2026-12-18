#pragma once
#include <array>
#include <optional>
#include "wpi/hardware/bus/CANPort.hpp"

namespace chargerlib {
/// One port sample. Utilization is a fraction; -1 denotes an unavailable rate.
struct CanBusSample {
    bool available = false, canFD = false;
    double utilization = -1, maxBandwidth = -1, framesPerSecond = -1;
    int busOffCount = 0, txFullCount = 0, receiveErrorCount = 0, transmitErrorCount = 0;
};

/// Host overrides are indexed by SystemCore port number, not device ID.
struct CanBusMonitor {
    using Overrides = std::array<std::optional<CanBusSample>, 5>;
    /// Read utilization and counters; Alpha 8 lacks FD and rate metadata.
    static CanBusSample Read(wpi::CANPort port);
};
}