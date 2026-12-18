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

/// MegaTag1 field pose, capture time in seconds and tag quality including ambiguity.
struct MegaTag1Estimate {
    wpi::math::Pose2d pose{};
    wpi::units::second_t timestamp{};  // Local NT time, compensated to image capture.
    std::int32_t tagCount = 0;
    wpi::units::meter_t avgTagDistance{};
    double avgTagArea = 0.0;
    double maxTagAmbiguity = -1.0;  // Unavailable, not zero ambiguity.
};

/// Orientation-assisted field pose with capture time in seconds and tag statistics.
struct MegaTag2Estimate {
    wpi::math::Pose2d pose{};
    wpi::units::second_t timestamp{}; // With zero tags: 0 = absent, -1 = malformed NT payload.
    std::int32_t tagCount = 0;
    wpi::units::meter_t avgTagDistance{};
    double avgTagArea = 0.0;
};

/// Camera health, targeting offsets in degrees and independent field pose estimates.
struct VisionInputs {
    bool hasTarget = false;
    wpi::units::degree_t tx{};
    wpi::units::degree_t ty{};
    double ta = 0.0;
    MegaTag1Estimate megaTag1;
    MegaTag2Estimate megaTag2;
    bool connected = false;
};

/// Robot yaw in turns and yaw rate in turns/s for camera orientation updates.
struct RobotOrientation {
    wpi::units::turn_t yaw;
    wpi::units::turns_per_second_t yawRate;
};

/// Camera snapshot interface. Unsupported control requests do nothing by default.
class VisionIO {
public:
    /// Allow destruction through the IO interface.
    virtual ~VisionIO() = default;
    /// Fill the sensor snapshot; check connected before using the readings.
    virtual void UpdateInputs(VisionInputs& out) const = 0;
    /// Supply fresh yaw in turns and yaw rate in turns/s for orientation-assisted estimates.
    virtual void SetRobotOrientation(wpi::units::turn_t, wpi::units::turns_per_second_t) {}
    /// Request a camera IMU mode by its device-specific index.
    virtual void SetIMUMode(int) {}
    /// Request the camera IMU assistance weight.
    virtual void SetIMUAssistAlpha(double) {}
    /// Request a filter for the supplied field tag IDs.
    virtual void SetValidTagIds(std::span<const int>) {}
    /// Request the camera processing pipeline by index.
    virtual void SetPipeline(int) {}
};

// The injected instance must outlive the adapter and its topic handles.
/// Reads blue-origin Limelight poses and targeting data from NetworkTables.
class LimelightVisionIO final : public VisionIO {
public:
    /// Subscribe to the camera table on the default instance.
    explicit LimelightVisionIO(std::string_view tableName = "limelight");
    /// Select a table on the supplied instance and a freshness timeout in seconds.
    LimelightVisionIO(wpi::nt::NetworkTableInstance instance, std::string_view tableName,
                      wpi::units::second_t staleTimeout = wpi::units::second_t{0.5});
    /// Read camera health and estimates. Capture time already excludes latency; use the local NT
    /// clock.
    void UpdateInputs(VisionInputs& out) const override;
    /// Supply fresh yaw in turns and yaw rate in turns/s for orientation-assisted estimates.
    void SetRobotOrientation(wpi::units::turn_t yaw, wpi::units::turns_per_second_t yawRate) override;
    /// Request a camera IMU mode by its device-specific index.
    void SetIMUMode(int mode) override;
    /// Request the camera IMU assistance weight.
    void SetIMUAssistAlpha(double alpha) override;
    /// Request a filter for the supplied field tag IDs.
    void SetValidTagIds(std::span<const int> ids) override;
    /// Request the camera processing pipeline by index.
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

/// Injects camera snapshots and records control requests for tests.
class VisionIOSim final : public VisionIO {
public:
    /// Fill the sensor snapshot; check connected before using the readings.
    void UpdateInputs(VisionInputs& out) const override;
    /// Set target visibility, horizontal and vertical offsets in degrees and image area percent.
    void SetTarget(bool hasTarget, wpi::units::degree_t tx, wpi::units::degree_t ty, double ta);
    /// Supply a MegaTag1 estimate with its capture timestamp.
    void SetMegaTag1(const MegaTag1Estimate& estimate);
    /// Supply a MegaTag2 estimate with its capture timestamp.
    void SetMegaTag2(const MegaTag2Estimate& estimate);
    /// Inject a disconnect or restore connectivity for recovery tests.
    void SetConnected(bool connected);
    /// Supply fresh yaw in turns and yaw rate in turns/s for orientation-assisted estimates.
    void SetRobotOrientation(wpi::units::turn_t yaw, wpi::units::turns_per_second_t yawRate) override;
    /// Request a camera IMU mode by its device-specific index.
    void SetIMUMode(int mode) override;
    /// Request the camera IMU assistance weight.
    void SetIMUAssistAlpha(double alpha) override;
    /// Request a filter for the supplied field tag IDs.
    void SetValidTagIds(std::span<const int> ids) override;
    /// Request the camera processing pipeline by index.
    void SetPipeline(int index) override;
    /// Return the most recent orientation request, if any.
    std::optional<RobotOrientation> GetLastRobotOrientation() const { return orientation; }
    /// Return the last requested IMU mode, if any.
    std::optional<int> GetLastIMUMode() const { return imuMode; }
    /// Return the last requested assist weight, if any.
    std::optional<double> GetLastIMUAssistAlpha() const { return imuAssistAlpha; }
    /// Borrow the recorded tag selection until the next change or reset.
    const std::optional<std::vector<int>>& GetLastValidTagIds() const { return validTagIds; }
    /// Return the last requested pipeline index, if any.
    std::optional<int> GetLastPipeline() const { return pipeline; }
    /// Forget recorded control requests between test cases.
    void ClearControlHistory();

private:
    VisionInputs inputs;
    std::optional<RobotOrientation> orientation;
    std::optional<int> imuMode, pipeline;
    std::optional<double> imuAssistAlpha;
    std::optional<std::vector<int>> validTagIds;
};

}  // namespace chargerlib

/// WPILib wire codec for MegaTag2Estimate.
template <>
struct wpi::util::Struct<chargerlib::MegaTag2Estimate> {
    /// Return the stable wire name used to match recorded data.
    static constexpr std::string_view GetTypeName() { return "ChargerLibMegaTag2Estimate"; }
    /// Return the packed byte count, excluding native padding.
    static constexpr size_t GetSize() { return 52; }
    /// Describe serialized fields in wire order.
    static constexpr std::string_view GetSchema() {
        return "Pose2d pose;double timestampSeconds;int32 tagCount;double avgTagDistanceMeters;double avgTagArea";
    }
    /// Visit nested schemas for registration before logging.
    static void ForEachNested(std::invocable<std::string_view, std::string_view> auto fn) {
        wpi::util::ForEachStructSchema<wpi::math::Pose2d>(fn);
    }
    /// Encode in schema order into at least GetSize() writable bytes.
    static void Pack(std::span<uint8_t> data, const chargerlib::MegaTag2Estimate& value);
    /// Decode one record from at least GetSize() bytes in schema order.
    static chargerlib::MegaTag2Estimate Unpack(std::span<const uint8_t> data);
};

/// WPILib wire codec for MegaTag1Estimate.
template <>
struct wpi::util::Struct<chargerlib::MegaTag1Estimate> {
    /// Return the stable wire name used to match recorded data.
    static constexpr std::string_view GetTypeName() { return "ChargerLibMegaTag1Estimate"; }
    /// Return the packed byte count, excluding native padding.
    static constexpr size_t GetSize() { return 60; }
    /// Describe serialized fields in wire order.
    static constexpr std::string_view GetSchema() {
        return "Pose2d pose;double timestampSeconds;int32 tagCount;double avgTagDistanceMeters;double avgTagArea;double maxTagAmbiguity";
    }
    /// Visit nested schemas for registration before logging.
    static void ForEachNested(std::invocable<std::string_view, std::string_view> auto fn) {
        wpi::util::ForEachStructSchema<wpi::math::Pose2d>(fn);
    }
    /// Encode in schema order into at least GetSize() writable bytes.
    static void Pack(std::span<uint8_t> data, const chargerlib::MegaTag1Estimate& value);
    /// Decode one record from at least GetSize() bytes in schema order.
    static chargerlib::MegaTag1Estimate Unpack(std::span<const uint8_t> data);
};

/// WPILib wire codec for VisionInputs.
template <>
struct wpi::util::Struct<chargerlib::VisionInputs> {
    /// Return the stable wire name used to match recorded data.
    static constexpr std::string_view GetTypeName() { return "ChargerLibVisionInputs"; }
    /// Return the packed byte count, excluding native padding.
    static constexpr size_t GetSize() { return 138; }
    /// Describe serialized fields in wire order.
    static constexpr std::string_view GetSchema() {
        return "bool hasTarget;double txDegrees;double tyDegrees;double ta;"
               "ChargerLibMegaTag1Estimate megaTag1;ChargerLibMegaTag2Estimate megaTag2;bool connected";
    }
    /// Visit nested schemas for registration before logging.
    static void ForEachNested(std::invocable<std::string_view, std::string_view> auto fn) {
        wpi::util::ForEachStructSchema<chargerlib::MegaTag1Estimate>(fn);
        wpi::util::ForEachStructSchema<chargerlib::MegaTag2Estimate>(fn);
    }
    /// Encode in schema order into at least GetSize() writable bytes.
    static void Pack(std::span<uint8_t> data, const chargerlib::VisionInputs& value);
    /// Decode one record from at least GetSize() bytes in schema order.
    static chargerlib::VisionInputs Unpack(std::span<const uint8_t> data);
};

static_assert(wpi::util::StructSerializable<chargerlib::VisionInputs>);
static_assert(wpi::util::StructSerializable<chargerlib::MegaTag1Estimate>);
static_assert(wpi::util::StructSerializable<chargerlib::MegaTag2Estimate>);
static_assert(wpi::util::HasNestedStruct<chargerlib::VisionInputs>);
static_assert(wpi::util::HasNestedStruct<chargerlib::MegaTag1Estimate>);
static_assert(wpi::util::HasNestedStruct<chargerlib::MegaTag2Estimate>);