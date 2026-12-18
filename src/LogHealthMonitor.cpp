#include "chargerlib/core/LogHealthMonitor.hpp"
#include <algorithm>
#include <fstream>
#include <format>
#include <stdexcept>

namespace chargerlib {
namespace fs = std::filesystem;
namespace {
std::optional<std::uintmax_t> CheckStorage(const fs::path& dir) {
    std::error_code ec;
    const auto space = fs::space(dir, ec);
    if (ec || !fs::is_directory(dir, ec)) return {};
    if (!space.available) return 0;
    const auto path = dir / std::format(".charger-{}", std::chrono::steady_clock::now().time_since_epoch().count());
    std::ofstream test{path, std::ios::out | std::ios::noreplace};
    if (!test) return {};
    test.put('1');
    test.close();
    if (!fs::remove(path, ec) || !test) return {};
    return space.available;
}
}

LogHealthMonitor::LogHealthMonitor(Path dir, std::uintmax_t bytes, std::chrono::seconds interval, Probe check)
    : directory{std::move(dir)}, reserve{bytes}, timeout{interval}, probe{check ? std::move(check) : CheckStorage} {
    if (directory.empty() || timeout.count() <= 0) throw std::invalid_argument{"Invalid log monitor settings"};
}

LogHealthMonitor::Path LogHealthMonitor::Update(Path filename, bool allowRename, std::string_view match,
                                               Wall::time_point wall, Clock::time_point now) {
    using namespace std::chrono;
    valid = wall >= sys_days{year{2026}/January/1};
    const auto free = probe(directory);
    missing.Set(!free);
    low.Set(free && (*free == 0 || *free < reserve));
    renameError.Set(false);
    std::error_code ec;
    const auto file = directory / filename;
    if (!free || filename.has_parent_path() || filename.has_root_path() || filename.extension() != ".wpilog" ||
        !fs::is_regular_file(fs::symlink_status(file, ec))) {
        stalled.Set(free.has_value());
        tracked.clear();
        return filename;
    }
    const auto bytes = fs::file_size(file, ec);
    if (ec) {
        stalled.Set(true);
        return filename;
    }
    if (tracked != filename || bytes != size || now < progress) progress = now;
    stalled.Set((tracked == filename && bytes < size) || now - progress >= timeout);
    size = bytes;
    tracked = filename;
    const auto name = filename.string();
    const bool pending = name.starts_with("WPILIB_TBD_") || name.starts_with("WPILIB_1970") ||
                         name.starts_with("FRC_1970") || name.starts_with("1970") || name.starts_with("TBD_");
    if (!allowRename || !pending || (!valid && match.empty())) return tracked;
    std::string label = valid ? std::format("{:%Y%m%d_%H%M%S}", floor<seconds>(wall)) : "Match";
    if (!match.empty()) {
        label += '_';
        for (char c : match.substr(0, 48))
            label += (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ? c : '_';
    }
    const Path next = label + "_" + name;
    const Path target = directory / next;
    // Reserve the destination exclusively (including on FAT, which lacks hard links).
    std::ofstream reservation{target, std::ios::out | std::ios::noreplace};
    if (!reservation) {
        renameError.Set(true);
        return tracked;
    }
    reservation.close();
    fs::rename(file, target, ec);
    renameError.Set(static_cast<bool>(ec));
    if (ec) fs::remove(target, ec);
    else tracked = next;
    return tracked;
}
}