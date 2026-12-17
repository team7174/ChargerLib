#pragma once

#include "chargerlib/core/VisionIO.hpp"

namespace chargerlib {

enum class VisionSource { MegaTag1, MegaTag2 };
enum class VisionFilterMode { EnabledTracking, DisabledHeadingSeed };

enum class VisionRejectReason {
    None, Disconnected, NoTags, NonFinite, InvalidTimestamp, FutureTimestamp, StaleTimestamp,
    DuplicateTimestamp, OutOfOrderTimestamp, OutOfBounds, ExcessiveYawRate, InvalidDistance,
    TooFarSingleTag, TooFarMultiTag, TagAreaTooSmall, MissingAmbiguity, HighAmbiguity,
    InsufficientTagsForHeading, MalformedMegaTag2
};

struct VisionMeasurement {
    wpi::math::Pose2d pose;
    wpi::units::second_t timestamp;
    double xyStdDev;     // Meters, applied to both translation axes.
    double thetaStdDev;  // Radians.
    VisionSource source;
};

struct VisionFilterResult {
    std::optional<VisionMeasurement> measurement;
    VisionRejectReason reason;
};

struct VisionPoseFilterConfig {
    wpi::units::meter_t minX{}, maxX{}, minY{}, maxY{};  // Supply field maxima before construction.
    wpi::units::turns_per_second_t maxMegaTag2YawRate{2};
    double maxSingleTagAmbiguity = 0.20;
    wpi::units::meter_t maxSingleTagDistance{3}, maxMultiTagDistance{6};
    double minTagArea = 0.05;
    wpi::units::second_t maxMeasurementAge{0.5}, futureTimestampTolerance{0.02};
    wpi::units::meter_t baseXYStdDev{0.10}, minXYStdDev{0.02};
    wpi::units::radian_t baseThetaStdDev{0.15}, ignoredThetaStdDev{1e7};
    bool allowMegaTag1Fallback = true;
    bool rejectNonIncreasingTimestamps = true;
};

// Use one instance per camera. No internal clock or robot enable-state dependency.
class VisionPoseFilter {
public:
    explicit VisionPoseFilter(const VisionPoseFilterConfig& config);
    VisionFilterResult Evaluate(const VisionInputs& inputs, wpi::units::turns_per_second_t yawRate,
                                VisionFilterMode mode, wpi::units::second_t now);
    void Reset() { lastAcceptedTimestamp.reset(); }
    const VisionPoseFilterConfig& GetConfig() const { return config; }
    std::optional<wpi::units::second_t> GetLastAcceptedTimestamp() const { return lastAcceptedTimestamp; }

private:
    VisionPoseFilterConfig config;
    std::optional<wpi::units::second_t> lastAcceptedTimestamp;
};

}  // namespace chargerlib