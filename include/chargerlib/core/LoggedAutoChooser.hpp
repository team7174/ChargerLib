#pragma once

#include <string>
#include <vector>
#include "wpi/datalog/DataLog.hpp"
#include "wpi/nt/NetworkTableInstance.hpp"
#include "wpi/nt/StringArrayTopic.hpp"
#include "wpi/nt/StringTopic.hpp"
#include "wpi/system/DataLogManager.hpp"
#include "wpi/tunables/Selectable.hpp"

namespace chargerlib {
/// Alpha 8 autonomous name chooser; the host builds commands from the selected name.
class LoggedAutoChooser {
public:
    /// Publish the initial selection and ordered options. The first option is the default.
    explicit LoggedAutoChooser(std::vector<std::string> names,
        wpi::log::DataLog& log = wpi::DataLogManager::GetLog(),
        wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::GetDefault());
    /// Close both direct log registrations.
    ~LoggedAutoChooser();
    /// Publish this tunable through the host; use the wrapper to change the default.
    wpi::tunables::ComplexTunable& Tunable() { return chooser; }
    /// Return the effective autonomous name for a host command factory.
    std::string GetSelected() const { return chooser.GetSelected(); }
    /// Change the fallback without overriding an explicit dashboard choice.
    void SetDefault(std::string_view name);

private:
    void Record(const std::string& name);
    std::vector<std::string> options;
    std::string last;
    wpi::log::StringLogEntry selectedLog;
    wpi::log::StringArrayLogEntry optionsLog;
    wpi::nt::StringPublisher selectedPublisher;
    wpi::nt::StringArrayPublisher optionsPublisher;
    wpi::tunables::Selectable<std::string> chooser;
};
}  // namespace chargerlib