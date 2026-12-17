#pragma once
#include <span>
#include "wpi/datalog/DataLog.hpp"
#include "wpi/math/geometry/struct/Pose3dStruct.hpp"
#include "wpi/nt/NetworkTableInstance.hpp"
#include "wpi/nt/StructArrayTopic.hpp"
#include "wpi/system/DataLogManager.hpp"

namespace chargerlib {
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
    Robot3DPoseLogger(wpi::log::DataLog& log = wpi::DataLogManager::GetLog(),
                      wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::GetDefault())
        : measured{log, nt, "/Subsystems/Robot3D/Measured"}, ghost{log, nt, "/Subsystems/Robot3D/Setpoint"} {}
    void Log(std::span<const Pose> components, std::span<const Pose> setpoints = {}) {
        measured.Write(components);
        ghost.Write(setpoints);
    }
};
}