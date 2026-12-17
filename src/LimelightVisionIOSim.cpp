#include "chargerlib/core/LimelightVisionIOSim.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace chargerlib {
using namespace wpi::units;
LimelightVisionIOSim::LimelightVisionIOSim(std::vector<VisionTag> layout, CameraSimConfig c)
    : tags{std::move(layout)}, config{c}, random{c.seed} {
    const auto valid = [](auto x) { return std::isfinite(x.value()) && x.value() >= 0; };
    if (!valid(c.latency) || !valid(c.xyNoise) || !valid(c.headingNoise) || !valid(c.range) ||
        c.range.value() == 0 || !(c.horizontal.value() > 0 && c.horizontal.value() < 180) ||
        !(c.vertical.value() > 0 && c.vertical.value() < 180))
        throw std::invalid_argument{"Invalid simulated camera parameters"};
}

void LimelightVisionIOSim::Update(const wpi::math::Pose2d& pose, second_t now) {
    frame = {};
    if (!online || !std::isfinite(now.value()) || !std::isfinite(pose.X().value()) ||
        !std::isfinite(pose.Y().value()) || !std::isfinite(pose.Rotation().Radians().value())) return;
    ++heartbeat;
    frame.connected = true;
    const auto camera = wpi::math::Pose3d{pose}.TransformBy(config.cameraToRobot.Inverse());
    const double width = std::tan(radian_t{config.horizontal}.value() / 2);
    const double height = std::tan(radian_t{config.vertical}.value() / 2);
    int count = 0;
    meter_t distance{};
    double area = 0;
    for (const auto& tag : tags) {
        if (!allowed.empty() && std::ranges::find(allowed, tag.id) == allowed.end()) continue;
        const auto relative = tag.pose.RelativeTo(camera);
        const double x = relative.X().value(), y = relative.Y().value(), z = relative.Z().value();
        const auto d = relative.Translation().Norm();
        if (!(x > 0 && d <= config.range && std::abs(y) <= x * width && std::abs(z) <= x * height)) continue;
        // Project a front-facing 165 mm square onto the image plane (percent).
        const double percent = std::min(100.0, 100 * 0.165 * 0.165 / (4 * width * height * x * x));
        if (percent > frame.ta) {
            frame.tx = radian_t{std::atan2(-y, x)};
            frame.ty = radian_t{std::atan2(z, x)};
            frame.ta = percent;
        }
        ++count;
        area += percent;
        distance += d;
    }
    if (!count) return;
    frame.hasTarget = true;
    const auto capture = now - config.latency;
    const auto noisy = [&](double headingScale) {
        return wpi::math::Pose2d{pose.X() + config.xyNoise * normal(random),
            pose.Y() + config.xyNoise * normal(random), pose.Rotation() +
                wpi::math::Rotation2d{config.headingNoise * (headingScale * normal(random))}};
    };
    frame.megaTag1 = {noisy(1), capture, count, distance / count, area / count, 0.05};
    frame.megaTag2 = {noisy(0.25), capture, count, distance / count, area / count};
}
}