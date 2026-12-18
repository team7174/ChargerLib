#pragma once
#include <chrono>
#include <filesystem>
#include <functional>
#include <optional>
#include <string_view>
#include "wpi/util/Alert.hpp"

namespace chargerlib {
/// Tracks one explicitly selected WPILOG. Call off the scheduler thread.
class LogHealthMonitor {
public:
    using Path = std::filesystem::path;
    using Wall = std::chrono::system_clock;
    using Clock = std::chrono::steady_clock;
    /// Return available bytes, or nullopt for missing/unwritable storage.
    using Probe = std::function<std::optional<std::uintmax_t>(const Path&)>;
    /// Set the expected USB directory, free-space reserve and maximum silent interval.
    explicit LogHealthMonitor(Path directory, std::uintmax_t reserve = 64 * 1024 * 1024,
                              std::chrono::seconds timeout = std::chrono::seconds{5}, Probe probe = {});
    /// Supply the current basename and optionally injected timestamps. Only rename owned files;
    /// DataLogManager controls its own active filename. Return the resulting basename.
    Path Update(Path filename, bool allowRename = false, std::string_view match = {},
                Wall::time_point wall = Wall::now(), Clock::time_point now = Clock::now());
    /// Wall time is valid independently of the monotonic stall timer.
    bool WallClockValid() const { return valid; }
    /// Expected directory is absent or not writable.
    bool Missing() const { return missing.Get(); }
    /// Free space is below the configured reserve.
    bool LowSpace() const { return low.Get(); }
    /// File inaccessible, truncated, or not growing.
    bool Stalled() const { return stalled.Get(); }
    /// Requested rename failed or would overwrite an existing file.
    bool RenameFailed() const { return renameError.Get(); }
private:
    Path directory, tracked;
    std::uintmax_t reserve, size = 0;
    std::chrono::seconds timeout;
    Probe probe;
    Clock::time_point progress{};
    bool valid = false;
    using Alert = wpi::util::Alert;
    Alert missing{"ChargerLib", "USB", "USB log storage missing or unwritable", Alert::Level::MEDIUM};
    Alert low{"ChargerLib", "USB space", "USB log storage full or low", Alert::Level::MEDIUM};
    Alert stalled{"ChargerLib", "WPILOG", "Log writer failed or stalled", Alert::Level::MEDIUM};
    Alert renameError{"ChargerLib", "WPILOG name", "Log rename failed", Alert::Level::MEDIUM};
};
}