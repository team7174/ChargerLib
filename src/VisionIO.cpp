#include "chargerlib/core/VisionIO.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include "wpi/nt/ntcore_cpp.hpp"

using namespace wpi::units;
using wpi::util::PackStruct;
using wpi::util::UnpackStruct;

namespace chargerlib {
namespace {
constexpr size_t kPoseHeader = 11;
constexpr size_t kFiducialSize = 7;

std::string CameraPath(std::string_view tableName) {
    if (tableName.starts_with('/')) tableName.remove_prefix(1);
    if (tableName.empty() || tableName.ends_with('/') || tableName.find("//") != tableName.npos ||
        tableName.find('\0') != tableName.npos) {
        throw std::invalid_argument{"Invalid Limelight table name"};
    }
    return "/" + std::string{tableName} + "/";
}

template <typename Estimate>
Estimate DecodePose(std::span<const double> data, std::int64_t time) {
    if (data.size() < kPoseHeader || time <= 0) return {};
    for (size_t index = 0; index < kPoseHeader; ++index) {
        if (!std::isfinite(data[index])) return {};
    }
    const double count = data[7];
    // Alpha 8 NTCore uses nanosecond local timestamps; Limelight latency is milliseconds.
    const double capture = static_cast<double>(time) * 1e-9 - data[6] * 1e-3;
    if (capture <= 0 || data[6] < 0 || data[9] < 0 || data[10] < 0 || count < 0 ||
        count > std::numeric_limits<std::int32_t>::max() || count != std::trunc(count)) {
        return {};
    }
    return {wpi::math::Pose2d{meter_t{data[0]}, meter_t{data[1]}, wpi::math::Rotation2d{degree_t{data[5]}}},
            second_t{capture}, static_cast<std::int32_t>(count), meter_t{data[9]}, data[10]};
}

double MaxAmbiguity(std::span<const double> data, std::int32_t count) {
    if (count <= 0 || data.size() < kPoseHeader ||
        static_cast<size_t>(count) > (data.size() - kPoseHeader) / kFiducialSize) return -1.0;
    double maximum = 0;
    for (size_t i = 0; i < static_cast<size_t>(count); ++i) {
        const double value = data[kPoseHeader + i * kFiducialSize + 6];
        if (!std::isfinite(value) || value < 0 || value > 1) return -1.0;
        maximum = std::max(maximum, value);
    }
    return maximum;
}

std::array<double, 6> Orientation(turn_t yaw, turns_per_second_t yawRate) {
    const double degrees = degree_t{yaw}.value();
    const double rate = degrees_per_second_t{yawRate}.value();
    if (!std::isfinite(degrees) || !std::isfinite(rate)) {
        throw std::invalid_argument{"Limelight orientation must be finite in degrees"};
    }
    return {degrees, rate, 0, 0, 0, 0};
}

int CheckedMode(int mode) {
    if (mode < 0 || mode > 4) throw std::invalid_argument{"Limelight IMU mode must be in [0, 4]"};
    return mode;
}
double CheckedAlpha(double alpha) {
    if (!std::isfinite(alpha) || alpha < 0 || alpha > 1)
        throw std::invalid_argument{"Limelight IMU assist alpha must be in [0, 1]"};
    return alpha;
}
void ValidateIds(std::span<const int> ids) {
    if (std::ranges::any_of(ids, [](int id) { return id < 0; }))
        throw std::invalid_argument{"Limelight tag IDs must be nonnegative"};
}
int CheckedPipeline(int index) {
    if (index < 0) throw std::invalid_argument{"Limelight pipeline index must be nonnegative"};
    return index;
}
}  // namespace

LimelightVisionIO::LimelightVisionIO(std::string_view tableName)
    : LimelightVisionIO{wpi::nt::NetworkTableInstance::GetDefault(), tableName} {}

LimelightVisionIO::LimelightVisionIO(wpi::nt::NetworkTableInstance instance, std::string_view tableName,
                                     second_t staleTimeout)
    : instance{instance}, staleTimeout{staleTimeout} {
    if (!std::isfinite(staleTimeout.value()) || staleTimeout.value() <= 0) {
        throw std::invalid_argument{"Limelight stale timeout must be finite and positive"};
    }
    const auto path = CameraPath(tableName);
    // Equal values from successive frames still carry new timestamps.
    wpi::nt::PubSubOptions samples;
    samples.keepDuplicates = true;
    target = instance.GetIntegerTopic(path + "tv").Subscribe(0, samples);
    legacyTarget = instance.GetDoubleTopic(path + "tv").Subscribe(0, samples);
    tx = instance.GetDoubleTopic(path + "tx").Subscribe(0, samples);
    ty = instance.GetDoubleTopic(path + "ty").Subscribe(0, samples);
    ta = instance.GetDoubleTopic(path + "ta").Subscribe(0, samples);
    heartbeat = instance.GetDoubleTopic(path + "hb").Subscribe(0);
    mt1 = instance.GetDoubleArrayTopic(path + "botpose_wpiblue").Subscribe({});
    mt2 = instance.GetDoubleArrayTopic(path + "botpose_orb_wpiblue").Subscribe({});
    orientation = instance.GetDoubleArrayTopic(path + "robot_orientation_set").Publish();
    validTagIds = instance.GetDoubleArrayTopic(path + "fiducial_id_filters_set").Publish();
    imuMode = instance.GetDoubleTopic(path + "imumode_set").Publish();
    imuAssistAlpha = instance.GetDoubleTopic(path + "imuassistalpha_set").Publish();
    pipeline = instance.GetDoubleTopic(path + "pipeline").Publish();
}

void LimelightVisionIO::UpdateInputs(VisionInputs& out) const {
    out = {};
    const auto a = mt1.GetAtomic();
    const auto b = mt2.GetAtomic();
    const auto tv = target.GetAtomic();
    const auto tvDouble = legacyTarget.GetAtomic();
    const auto x = tx.GetAtomic();
    const auto y = ty.GetAtomic();
    const auto area = ta.GetAtomic();
    const auto hb = heartbeat.GetAtomic();
    const auto now = wpi::nt::Now();
    const auto fresh = [&](std::int64_t time) {
        return time > 0 && time <= now && static_cast<double>(now - time) * 1e-9 <= staleTimeout.value();
    };
    if (hb.time > 0 && hb.time <= now && std::isfinite(hb.value) &&
        (!lastHeartbeat || hb.value != *lastHeartbeat)) {
        lastHeartbeat = hb.value;
        lastHeartbeatProgress = hb.time;
    }
    out.connected = lastHeartbeat ? fresh(lastHeartbeatProgress) :
        fresh(a.time) || fresh(b.time) || fresh(tv.time) || fresh(tvDouble.time) ||
        fresh(x.time) || fresh(y.time) || fresh(area.time);
    const bool detected = tv.time >= tvDouble.time ? fresh(tv.time) && tv.value == 1 :
                                                     fresh(tvDouble.time) && tvDouble.value == 1.0;
    // A live heartbeat alone cannot authorize aiming from a frozen offset.
    if (out.connected && detected && fresh(x.time) && fresh(y.time) && fresh(area.time) &&
        std::isfinite(x.value) && std::isfinite(y.value) && std::isfinite(area.value) && area.value >= 0) {
        out.hasTarget = true;
        out.tx = degree_t{x.value};
        out.ty = degree_t{y.value};
        out.ta = area.value;
    }
    out.megaTag1 = DecodePose<MegaTag1Estimate>(a.value, a.time);
    out.megaTag1.maxTagAmbiguity = MaxAmbiguity(a.value, out.megaTag1.tagCount);
    // A typed subscriber returns its default for an incompatible publisher too.
    // Only an absent topic or a compatible publisher awaiting its first sample is missing.
    using wpi::nt::NetworkTableType;
    const auto type = mt2.GetTopic().GetType();
    if (type == NetworkTableType::DOUBLE_ARRAY && b.time != 0) {
        out.megaTag2 = DecodePose<MegaTag2Estimate>(b.value, b.time);
        if (out.megaTag2.timestamp == second_t{}) out.megaTag2.timestamp = second_t{-1};
    } else if (type != NetworkTableType::UNASSIGNED && type != NetworkTableType::DOUBLE_ARRAY) {
        out.megaTag2.timestamp = second_t{-1};
    }
}

void LimelightVisionIO::SetRobotOrientation(turn_t yaw, turns_per_second_t yawRate) {
    const auto values = Orientation(yaw, yawRate);
    orientation.Set(values);
    instance.Flush();
}

void LimelightVisionIO::SetIMUMode(int mode) {
    imuMode.Set(CheckedMode(mode));
}

void LimelightVisionIO::SetIMUAssistAlpha(double alpha) {
    imuAssistAlpha.Set(CheckedAlpha(alpha));
}

void LimelightVisionIO::SetValidTagIds(std::span<const int> ids) {
    ValidateIds(ids);
    const std::vector<double> values{ids.begin(), ids.end()};
    validTagIds.Set(values);
}

void LimelightVisionIO::SetPipeline(int index) {
    pipeline.Set(CheckedPipeline(index));
}

void VisionIOSim::UpdateInputs(VisionInputs& out) const { out = inputs; }
void VisionIOSim::SetTarget(bool hasTarget, degree_t tx, degree_t ty, double ta) {
    inputs.hasTarget = hasTarget;
    inputs.tx = tx;
    inputs.ty = ty;
    inputs.ta = ta;
}
void VisionIOSim::SetMegaTag1(const MegaTag1Estimate& estimate) { inputs.megaTag1 = estimate; }
void VisionIOSim::SetMegaTag2(const MegaTag2Estimate& estimate) { inputs.megaTag2 = estimate; }
void VisionIOSim::SetConnected(bool connected) { inputs.connected = connected; }
void VisionIOSim::SetRobotOrientation(turn_t yaw, turns_per_second_t yawRate) {
    Orientation(yaw, yawRate);
    orientation = {yaw, yawRate};
}
void VisionIOSim::SetIMUMode(int mode) { imuMode = CheckedMode(mode); }
void VisionIOSim::SetIMUAssistAlpha(double alpha) { imuAssistAlpha = CheckedAlpha(alpha); }
void VisionIOSim::SetValidTagIds(std::span<const int> ids) {
    ValidateIds(ids);
    validTagIds.emplace(ids.begin(), ids.end());
}
void VisionIOSim::SetPipeline(int index) { pipeline = CheckedPipeline(index); }
void VisionIOSim::ClearControlHistory() {
    orientation.reset();
    imuMode.reset();
    imuAssistAlpha.reset();
    validTagIds.reset();
    pipeline.reset();
}

}  // namespace chargerlib

void wpi::util::Struct<chargerlib::MegaTag2Estimate>::Pack(
    std::span<uint8_t> data, const chargerlib::MegaTag2Estimate& value) {
    PackStruct(data.subspan<0, 24>(), value.pose);
    PackStruct(data.subspan<24, 8>(), value.timestamp.value());
    PackStruct(data.subspan<32, 4>(), value.tagCount);
    PackStruct(data.subspan<36, 8>(), value.avgTagDistance.value());
    PackStruct(data.subspan<44, 8>(), value.avgTagArea);
}

chargerlib::MegaTag2Estimate wpi::util::Struct<chargerlib::MegaTag2Estimate>::Unpack(
    std::span<const uint8_t> data) {
    return {UnpackStruct<wpi::math::Pose2d>(data.subspan<0, 24>()),
            second_t{UnpackStruct<double>(data.subspan<24, 8>())},
            UnpackStruct<std::int32_t>(data.subspan<32, 4>()),
            meter_t{UnpackStruct<double>(data.subspan<36, 8>())},
            UnpackStruct<double>(data.subspan<44, 8>())};
}

void wpi::util::Struct<chargerlib::MegaTag1Estimate>::Pack(
    std::span<uint8_t> data, const chargerlib::MegaTag1Estimate& value) {
    PackStruct(data.subspan<0, 52>(), chargerlib::MegaTag2Estimate{
        value.pose, value.timestamp, value.tagCount, value.avgTagDistance, value.avgTagArea});
    PackStruct(data.subspan<52, 8>(), value.maxTagAmbiguity);
}

chargerlib::MegaTag1Estimate wpi::util::Struct<chargerlib::MegaTag1Estimate>::Unpack(
    std::span<const uint8_t> data) {
    const auto base = UnpackStruct<chargerlib::MegaTag2Estimate>(data.subspan<0, 52>());
    return {base.pose, base.timestamp, base.tagCount, base.avgTagDistance, base.avgTagArea,
            UnpackStruct<double>(data.subspan<52, 8>())};
}

void wpi::util::Struct<chargerlib::VisionInputs>::Pack(
    std::span<uint8_t> data, const chargerlib::VisionInputs& value) {
    PackStruct(data.subspan<0, 1>(), value.hasTarget);
    PackStruct(data.subspan<1, 8>(), value.tx.value());
    PackStruct(data.subspan<9, 8>(), value.ty.value());
    PackStruct(data.subspan<17, 8>(), value.ta);
    PackStruct(data.subspan<25, 60>(), value.megaTag1);
    PackStruct(data.subspan<85, 52>(), value.megaTag2);
    PackStruct(data.subspan<137, 1>(), value.connected);
}

chargerlib::VisionInputs wpi::util::Struct<chargerlib::VisionInputs>::Unpack(
    std::span<const uint8_t> data) {
    return {UnpackStruct<bool>(data.subspan<0, 1>()),
            degree_t{UnpackStruct<double>(data.subspan<1, 8>())},
            degree_t{UnpackStruct<double>(data.subspan<9, 8>())},
            UnpackStruct<double>(data.subspan<17, 8>()),
            UnpackStruct<chargerlib::MegaTag1Estimate>(data.subspan<25, 60>()),
            UnpackStruct<chargerlib::MegaTag2Estimate>(data.subspan<85, 52>()),
            UnpackStruct<bool>(data.subspan<137, 1>())};
}