#pragma once

#include <string>
#include <string_view>
#include "wpi/util/json.hpp"

namespace chargerlib {
/// One unit spelling for direct WPILOG records and NT4 topic properties.
struct UnitMetadata {
    /// Encode a unit as compact JSON for the entry constructor.
    static std::string Json(std::string_view unit) {
        // Alpha 8 escapes slashes by default. Keep compound unit names literal.
        auto json = wpi::util::json::object("unit", unit).to_string();
        for (auto i = json.find("\\/"); i != std::string::npos; i = json.find("\\/", i + 1)) {
            json.erase(i, 1);
        }
        return json;
    }
    /// Publish and set only the unit property, preserving other metadata.
    static auto Publish(auto topic, std::string_view unit) {
        auto publisher = topic.Publish();
        topic.SetProperty("unit", std::string{unit});
        return publisher;
    }
};
}  // namespace chargerlib