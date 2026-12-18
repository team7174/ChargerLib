#pragma once

#include "chargerlib/core/VisionIO.hpp"

namespace chargerlib {

/// Identifies the algorithm behind an accepted measurement.
enum class VisionSource { MegaTag1, MegaTag2 };
/// Choose enabled tracking or disabled heading initialization.
enum class VisionFilterMode { EnabledTracking, DisabledHeadingSeed };

/// Explains why a camera sample failed validation.
enum class VisionRejectReason {
    None, Disconnected, NoTags, NonFinite, InvalidTimestamp, FutureTimestamp, StaleTimestamp,
    DuplicateTimestamp, OutOfOrderTimestamp, OutOfBounds, ExcessiveYawRate, InvalidDistance,
    TooFarSingleTag, TooFarMultiTag, TagAreaTooSmall, MissingAmbiguity, HighAmbiguity,
    InsufficientTagsForHeading, MalformedMegaTag2
};

/// Estimator input with capture time in seconds and uncertainty in meters and radians.
struct VisionMeasurement {
    wpi::math::Pose2d pose;
    wpi::units::second_t timestamp;
    double xyStdDev;     // Meters, applied to both translation axes.
    double thetaStdDev;  // Radians.
    VisionSource source;
};

/// Optional accepted pose and the reason for rejection when absent.
struct VisionFilterResult {
    std::optional<VisionMeasurement> measurement;
    VisionRejectReason reason;
};

/// Field bounds, quality gates, timing tolerances and uncertainty model.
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
/// Filters successive frames from one camera; never share timestamp history across cameras.
class VisionPoseFilter {
public:
    /// Supply valid field bounds in meters before constructing the filter.
    explicit VisionPoseFilter(const VisionPoseFilterConfig& config);
    /// Use seconds on the capture clock and yaw rate in turns/s. Only fuse a populated
    /// measurement.
    VisionFilterResult Evaluate(const VisionInputs& inputs, wpi::units::turns_per_second_t yawRate,
                                VisionFilterMode mode, wpi::units::second_t now);
    /// Forget the last accepted time before starting a new timeline.
    void Reset() { lastAcceptedTimestamp.reset(); }
    /// Borrow the validation settings used by this filter.
    const VisionPoseFilterConfig& GetConfig() const { return config; }
    /// Return the latest accepted capture time, or nullopt before acceptance.
    std::optional<wpi::units::second_t> GetLastAcceptedTimestamp() const { return lastAcceptedTimestamp; }

private:
    VisionPoseFilterConfig config;
    std::optional<wpi::units::second_t> lastAcceptedTimestamp;
};

}  // namespace chargerlib