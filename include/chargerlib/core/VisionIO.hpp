#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

#include "wpi/math/geometry/struct/Pose2dStruct.hpp"
#include "wpi/nt/DoubleArrayTopic.hpp"
#include "wpi/nt/DoubleTopic.hpp"
#include "wpi/nt/IntegerTopic.hpp"
#include "wpi/nt/NetworkTableInstance.hpp"
#include "wpi/units/angle.hpp"
#include "wpi/units/angular_velocity.hpp"
#include "wpi/units/length.hpp"
#include "wpi/units/time.hpp"

namespace chargerlib {

struct MegaTag1Estimate {
    wpi::math::Pose2d pose{};
    wpi::units::second_t timestamp{};  // Local NT time, compensated to image capture.
    std::int32_t tagCount = 0;
    wpi::units::meter_t avgTagDistance{};
    double avgTagArea = 0.0;
    double maxTagAmbiguity = -1.0;  // Unavailable, not zero ambiguity.
};

struct MegaTag2Estimate {
    wpi::math::Pose2d pose{};
    wpi::units::second_t timestamp{}; // With zero tags: 0 = absent, -1 = malformed NT payload.
    std::int32_t tagCount = 0;
    wpi::units::meter_t avgTagDistance{};
    double avgTagArea = 0.0;
};

struct VisionInputs {
    bool hasTarget = false;
    wpi::units::degree_t tx{};
    wpi::units::degree_t ty{};
    double ta = 0.0;
    MegaTag1Estimate megaTag1;
    MegaTag2Estimate megaTag2;
    bool connected = false;
};

struct RobotOrientation {
    wpi::units::turn_t yaw;
    wpi::units::turns_per_second_t yawRate;
};

class VisionIO {
public:
    virtual ~VisionIO() = default;
    virtual void UpdateInputs(VisionInputs& out) const = 0;
    virtual void SetRobotOrientation(wpi::units::turn_t, wpi::units::turns_per_second_t) {}
    virtual void SetIMUMode(int) {}
    virtual void SetIMUAssistAlpha(double) {}
    virtual void SetValidTagIds(std::span<const int>) {}
    virtual void SetPipeline(int) {}
};

// The injected instance must outlive the adapter and its topic handles.
class LimelightVisionIO final : public VisionIO {
public:
    explicit LimelightVisionIO(std::string_view tableName = "limelight");
    LimelightVisionIO(wpi::nt::NetworkTableInstance instance, std::string_view tableName,
                      wpi::units::second_t staleTimeout = wpi::units::second_t{0.5});
    void UpdateInputs(VisionInputs& out) const override;
    void SetRobotOrientation(wpi::units::turn_t yaw, wpi::units::turns_per_second_t yawRate) override;
    void SetIMUMode(int mode) override;
    void SetIMUAssistAlpha(double alpha) override;
    void SetValidTagIds(std::span<const int> ids) override;
    void SetPipeline(int index) override;

private:
    wpi::nt::NetworkTableInstance instance;
    wpi::units::second_t staleTimeout;
    wpi::nt::IntegerSubscriber target;
    wpi::nt::DoubleSubscriber legacyTarget, tx, ty, ta, heartbeat;
    wpi::nt::DoubleArraySubscriber mt1, mt2;
    wpi::nt::DoubleArrayPublisher orientation, validTagIds;
    wpi::nt::DoublePublisher imuMode, imuAssistAlpha, pipeline;
    mutable std::optional<double> lastHeartbeat;
    mutable std::int64_t lastHeartbeatProgress = 0;
};

class VisionIOSim final : public VisionIO {
public:
    void UpdateInputs(VisionInputs& out) const override;
    void SetTarget(bool hasTarget, wpi::units::degree_t tx, wpi::units::degree_t ty, double ta);
    void SetMegaTag1(const MegaTag1Estimate& estimate);
    void SetMegaTag2(const MegaTag2Estimate& estimate);
    void SetConnected(bool connected);
    void SetRobotOrientation(wpi::units::turn_t yaw, wpi::units::turns_per_second_t yawRate) override;
    void SetIMUMode(int mode) override;
    void SetIMUAssistAlpha(double alpha) override;
    void SetValidTagIds(std::span<const int> ids) override;
    void SetPipeline(int index) override;
    std::optional<RobotOrientation> GetLastRobotOrientation() const { return orientation; }
    std::optional<int> GetLastIMUMode() const { return imuMode; }
    std::optional<double> GetLastIMUAssistAlpha() const { return imuAssistAlpha; }
    const std::optional<std::vector<int>>& GetLastValidTagIds() const { return validTagIds; }
    std::optional<int> GetLastPipeline() const { return pipeline; }
    void ClearControlHistory();

private:
    VisionInputs inputs;
    std::optional<RobotOrientation> orientation;
    std::optional<int> imuMode, pipeline;
    std::optional<double> imuAssistAlpha;
    std::optional<std::vector<int>> validTagIds;
};

}  // namespace chargerlib

template <>
struct wpi::util::Struct<chargerlib::MegaTag2Estimate> {
    static constexpr std::string_view GetTypeName() { return "ChargerLibMegaTag2Estimate"; }
    static constexpr size_t GetSize() { return 52; }
    static constexpr std::string_view GetSchema() {
        return "Pose2d pose;double timestampSeconds;int32 tagCount;double avgTagDistanceMeters;double avgTagArea";
    }
    static void ForEachNested(std::invocable<std::string_view, std::string_view> auto fn) {
        wpi::util::ForEachStructSchema<wpi::math::Pose2d>(fn);
    }
    static void Pack(std::span<uint8_t> data, const chargerlib::MegaTag2Estimate& value);
    static chargerlib::MegaTag2Estimate Unpack(std::span<const uint8_t> data);
};

template <>
struct wpi::util::Struct<chargerlib::MegaTag1Estimate> {
    static constexpr std::string_view GetTypeName() { return "ChargerLibMegaTag1Estimate"; }
    static constexpr size_t GetSize() { return 60; }
    static constexpr std::string_view GetSchema() {
        return "Pose2d pose;double timestampSeconds;int32 tagCount;double avgTagDistanceMeters;double avgTagArea;double maxTagAmbiguity";
    }
    static void ForEachNested(std::invocable<std::string_view, std::string_view> auto fn) {
        wpi::util::ForEachStructSchema<wpi::math::Pose2d>(fn);
    }
    static void Pack(std::span<uint8_t> data, const chargerlib::MegaTag1Estimate& value);
    static chargerlib::MegaTag1Estimate Unpack(std::span<const uint8_t> data);
};

template <>
struct wpi::util::Struct<chargerlib::VisionInputs> {
    static constexpr std::string_view GetTypeName() { return "ChargerLibVisionInputs"; }
    static constexpr size_t GetSize() { return 138; }
    static constexpr std::string_view GetSchema() {
        return "bool hasTarget;double txDegrees;double tyDegrees;double ta;"
               "ChargerLibMegaTag1Estimate megaTag1;ChargerLibMegaTag2Estimate megaTag2;bool connected";
    }
    static void ForEachNested(std::invocable<std::string_view, std::string_view> auto fn) {
        wpi::util::ForEachStructSchema<chargerlib::MegaTag1Estimate>(fn);
        wpi::util::ForEachStructSchema<chargerlib::MegaTag2Estimate>(fn);
    }
    static void Pack(std::span<uint8_t> data, const chargerlib::VisionInputs& value);
    static chargerlib::VisionInputs Unpack(std::span<const uint8_t> data);
};

static_assert(wpi::util::StructSerializable<chargerlib::VisionInputs>);
static_assert(wpi::util::StructSerializable<chargerlib::MegaTag1Estimate>);
static_assert(wpi::util::StructSerializable<chargerlib::MegaTag2Estimate>);
static_assert(wpi::util::HasNestedStruct<chargerlib::VisionInputs>);
static_assert(wpi::util::HasNestedStruct<chargerlib::MegaTag1Estimate>);
static_assert(wpi::util::HasNestedStruct<chargerlib::MegaTag2Estimate>);