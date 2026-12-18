#pragma once

#include <stdexcept>
#include <string_view>

#include "wpi/datalog/DataLog.hpp"
#include "wpi/nt/NetworkTableInstance.hpp"
#include "wpi/nt/StructTopic.hpp"
#include "wpi/system/DataLogManager.hpp"
#include "wpi/util/struct/Struct.hpp"

/// Forward one input snapshot to the supplied logger.
#define LOG_STRUCT_INPUTS(logger, inputs) ((logger).Log((inputs)))

namespace chargerlib {

// Keep the destinations alive through this logger's lifetime. Automatic NT
// logging can also capture the topic separately from this direct log entry.
/// Writes one serializable type to DataLog and NetworkTables at the same key.
template <typename T, typename... Info>
    requires wpi::util::StructSerializable<T, Info...>
class StructLogger {
public:
    /// Use a unique absolute path and initialized default sinks.
    explicit StructLogger(std::string_view path, Info... info)
        : StructLogger{ValidatePath(path), wpi::DataLogManager::GetLog(),
                       wpi::nt::NetworkTableInstance::GetDefault(), info...} {}

    /// Bind an absolute path to injected sinks that outlive this logger.
    StructLogger(std::string_view path, wpi::log::DataLog& log,
                 wpi::nt::NetworkTableInstance instance, Info... info)
        : entry{log, ValidatePath(path), info...},
          publisher{instance.GetStructTopic<T>(path, info...).Publish()} {}

    /// Append and publish the same snapshot.
    void Log(const T& value) {
        entry.Append(value);
        publisher.Set(value);
    }

private:
    static std::string_view ValidatePath(std::string_view path) {
        if (path.size() < 2 || path.front() != '/' || path.back() == '/' ||
            path.find("//") != std::string_view::npos || path.find('\0') != std::string_view::npos) {
            throw std::invalid_argument{"StructLogger requires a nonempty absolute topic path"};
        }
        return path;
    }

    wpi::log::StructLogEntry<T, Info...> entry;
    wpi::nt::StructPublisher<T, Info...> publisher;
};

}  // namespace chargerlib