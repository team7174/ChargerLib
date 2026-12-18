#pragma once
#include <span>
#include <vector>
#include "wpi/math/geometry/Transform3d.hpp"
#include "wpi/datalog/DataLog.hpp"
#include "wpi/math/geometry/struct/Pose3dStruct.hpp"
#include "wpi/nt/NetworkTableInstance.hpp"
#include "wpi/nt/StructArrayTopic.hpp"
#include "wpi/system/DataLogManager.hpp"

namespace chargerlib {
/// Publishes measured and desired component poses to both telemetry sinks.
class Robot3DPoseLogger {
    using Pose = wpi::math::Pose3d;
    struct Channel {
        wpi::log::StructArrayLogEntry<Pose> entry;
        wpi::nt::StructArrayPublisher<Pose> publisher;
        Channel(wpi::log::DataLog& log, wpi::nt::NetworkTableInstance nt, std::string_view key)
            : entry{log, key}, publisher{nt.GetStructArrayTopic<Pose>(key).Publish()} {}
        ~Channel() { entry.Finish(); }
        void Write(std::span<const Pose> poses) {
            entry.Append(poses);
            publisher.Set(poses);
        }
    } measured, ghost;
public:
    // Each link is relative to its predecessor. The base is not an output link.
    /// Compose successive local transforms in order, excluding the base pose itself.
    static std::vector<Pose> ComputeChain(std::span<const wpi::math::Transform3d> links,
                                          Pose base = {}) {
        std::vector<Pose> poses;
        poses.reserve(links.size());
        for (const auto& link : links) {
            base = base.TransformBy(link);
            poses.push_back(base);
        }
        return poses;
    }
    /// Keep the log and NetworkTables instance alive for this logger.
    Robot3DPoseLogger(wpi::log::DataLog& log = wpi::DataLogManager::GetLog(),
                      wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::GetDefault())
        : measured{log, nt, "/Subsystems/Robot3D/Measured"}, ghost{log, nt, "/Subsystems/Robot3D/Setpoint"} {}
    /// Write arrays in model order; omit setpoints to clear ghost poses.
    void Log(std::span<const Pose> components, std::span<const Pose> setpoints = {}) {
        measured.Write(components);
        ghost.Write(setpoints);
    }
};
}