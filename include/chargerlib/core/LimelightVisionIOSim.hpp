#pragma once
#include <random>
#include "chargerlib/core/VisionIO.hpp"
#include "wpi/math/geometry/Pose3d.hpp"
#include "wpi/math/geometry/Transform3d.hpp"

namespace chargerlib {
/// Field tag ID and three-dimensional field pose.
struct VisionTag { int id; wpi::math::Pose3d pose; };
/// Camera-to-robot mounting transform, full field of view, latency and noise model.
struct CameraSimConfig {
    wpi::math::Transform3d cameraToRobot{};
    wpi::units::degree_t horizontal{70}, vertical{50};
    wpi::units::meter_t range{8};
    wpi::units::second_t latency{0.03};
    wpi::units::meter_t xyNoise{};
    wpi::units::degree_t headingNoise{};
    std::uint32_t seed = 7174;
};

/// Projects field tags into delayed camera frames without buffering robot history.
class LimelightVisionIOSim final : public VisionIO {
public:
    /// Supply field tags and the camera model for this simulated view.
    explicit LimelightVisionIOSim(std::vector<VisionTag> tags, CameraSimConfig config = {});
    /// Pass the pose at capture and time of delivery in seconds; latency is subtracted once.
    void Update(const wpi::math::Pose2d& robotPose, wpi::units::second_t now);
    /// Fill the sensor snapshot; check connected before using the readings.
    void UpdateInputs(VisionInputs& out) const override { out = frame; }
    /// Inject a disconnect or restore connectivity for recovery tests.
    void SetConnected(bool value) { online = value; if (!value) frame = {}; }
    /// Restrict simulated observations to the supplied tag IDs.
    void SetValidTagIds(std::span<const int> ids) override { allowed.assign(ids.begin(), ids.end()); }
    /// Read the frame heartbeat, which advances even when no tags are visible while connected.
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