#pragma once
#include <random>
#include "chargerlib/core/VisionIO.hpp"
#include "wpi/math/geometry/Pose3d.hpp"
#include "wpi/math/geometry/Transform3d.hpp"

namespace chargerlib {
struct VisionTag { int id; wpi::math::Pose3d pose; };
struct CameraSimConfig {
    wpi::math::Transform3d cameraToRobot{};
    wpi::units::degree_t horizontal{70}, vertical{50};
    wpi::units::meter_t range{8};
    wpi::units::second_t latency{0.03};
    wpi::units::meter_t xyNoise{};
    wpi::units::degree_t headingNoise{};
    std::uint32_t seed = 7174;
};

class LimelightVisionIOSim final : public VisionIO {
public:
    explicit LimelightVisionIOSim(std::vector<VisionTag> tags, CameraSimConfig config = {});
    void Update(const wpi::math::Pose2d& robotPose, wpi::units::second_t now);
    void UpdateInputs(VisionInputs& out) const override { out = frame; }
    void SetConnected(bool value) { online = value; if (!value) frame = {}; }
    void SetValidTagIds(std::span<const int> ids) override { allowed.assign(ids.begin(), ids.end()); }
    std::uint64_t Heartbeat() const { return heartbeat; }
private:
    std::vector<VisionTag> tags;
    CameraSimConfig config;
    std::vector<int> allowed;
    VisionInputs frame{};
    bool online = true;
    std::uint64_t heartbeat = 0;
    std::mt19937 random;
    std::normal_distribution<double> normal;
};
}