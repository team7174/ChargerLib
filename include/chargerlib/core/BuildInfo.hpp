#pragma once

#include <string_view>

namespace chargerlib {
struct BuildInfo {
    std::string_view commit, ref, dirty, timestamp, configuration, target;
    // Values are static literals from a single translation unit.
    static BuildInfo Current();
};
}  // namespace chargerlib