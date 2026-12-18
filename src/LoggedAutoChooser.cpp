#include "chargerlib/core/LoggedAutoChooser.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace chargerlib {
namespace {
constexpr auto selectedPath = "/ChargerLib/Auto/Selected";
constexpr auto optionsPath = "/ChargerLib/Auto/Options";

std::vector<std::string> ValidateNames(std::vector<std::string> names) {
    if (names.empty()) throw std::invalid_argument{"Missing autonomous default"};
    for (const auto& name : names) {
        if (name.empty() || std::ranges::count(names, name) != 1)
            throw std::invalid_argument{"Expected unique nonempty autonomous names"};
    }
    return names;
}
}  // namespace

LoggedAutoChooser::LoggedAutoChooser(std::vector<std::string> names, wpi::log::DataLog& log,
                                     wpi::nt::NetworkTableInstance nt)
    : options{ValidateNames(std::move(names))}, selectedLog{log, selectedPath}, optionsLog{log, optionsPath},
      selectedPublisher{nt.GetStringTopic(selectedPath).Publish()},
      optionsPublisher{nt.GetStringArrayTopic(optionsPath).Publish()} {
    for (const auto& name : options) chooser.Add(name, name);
    SetDefault(options.front());
    chooser.OnChange([this](const std::string& name) { Record(name); });
}

LoggedAutoChooser::~LoggedAutoChooser() {
    selectedLog = {};
    optionsLog = {};
}

void LoggedAutoChooser::SetDefault(std::string_view name) {
    if (std::ranges::find(options, name) == options.end())
        throw std::invalid_argument{"Unknown autonomous default"};
    chooser.SetDefault(name);
    Record(GetSelected());
}

void LoggedAutoChooser::Record(const std::string& name) {
    if (last == name) return;
    last = name;
    selectedLog.Append(name);
    optionsLog.Append(options);
    selectedPublisher.Set(name);
    optionsPublisher.Set(options);
}
}  // namespace chargerlib