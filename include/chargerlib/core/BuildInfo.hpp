#pragma once

#include <string_view>

namespace chargerlib {
/// Build identity and target metadata for telemetry.
struct BuildInfo {
    std::string_view commit, ref, dirty, timestamp, configuration, target;
    // Values are static literals from a single translation unit.
    /// Read compile-time metadata, not the deployment time.
    static BuildInfo Current();
};
}  // namespace chargerlib