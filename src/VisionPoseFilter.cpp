#include "chargerlib/core/VisionPoseFilter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <type_traits>

using namespace wpi::units;

namespace chargerlib {
namespace {
using Reason = VisionRejectReason;

bool Nonnegative(double x) { return std::isfinite(x) && x >= 0; }
bool Positive(double x) { return std::isfinite(x) && x > 0; }

VisionFilterResult Reject(Reason reason) { return {std::nullopt, reason}; }

template <typename Estimate>
Reason Validate(const Estimate& estimate, bool headingSeed, second_t now,
                std::optional<second_t> last, const VisionPoseFilterConfig& config) {
    if (estimate.tagCount <= 0) return Reason::NoTags;
    if (headingSeed && estimate.tagCount < 2) return Reason::InsufficientTagsForHeading;
    const auto& pose = estimate.pose;
    for (const auto value : {pose.X().value(), pose.Y().value(), pose.Rotation().Radians().value(),
                             estimate.timestamp.value(), estimate.avgTagDistance.value(), estimate.avgTagArea}) {
        if (!std::isfinite(value)) return Reason::NonFinite;
    }
    if (estimate.timestamp.value() <= 0) return Reason::InvalidTimestamp;
    if (estimate.timestamp - now > config.futureTimestampTolerance) return Reason::FutureTimestamp;
    if (now - estimate.timestamp > config.maxMeasurementAge) return Reason::StaleTimestamp;
    if (config.rejectNonIncreasingTimestamps && last) {
        if (estimate.timestamp == *last) return Reason::DuplicateTimestamp;
        if (estimate.timestamp < *last) return Reason::OutOfOrderTimestamp;
    }
    if (pose.X() < config.minX || pose.X() > config.maxX || pose.Y() < config.minY || pose.Y() > config.maxY) {
        return Reason::OutOfBounds;
    }
    const auto distance = estimate.avgTagDistance;
    if (distance.value() < 0) return Reason::InvalidDistance;
    if (estimate.tagCount == 1 && distance > config.maxSingleTagDistance) return Reason::TooFarSingleTag;
    if (estimate.tagCount > 1 && distance > config.maxMultiTagDistance) return Reason::TooFarMultiTag;
    if (estimate.avgTagArea < config.minTagArea) return Reason::TagAreaTooSmall;
    if constexpr (std::is_same_v<Estimate, MegaTag1Estimate>) {
        if (estimate.tagCount == 1) {
            if (!std::isfinite(estimate.maxTagAmbiguity)) return Reason::NonFinite;
            if (estimate.maxTagAmbiguity < 0) return Reason::MissingAmbiguity;
            if (estimate.maxTagAmbiguity > config.maxSingleTagAmbiguity) return Reason::HighAmbiguity;
        }
    }
    return Reason::None;
}
}  // namespace

VisionPoseFilter::VisionPoseFilter(const VisionPoseFilterConfig& config) : config{config} {
    for (const auto x : {config.minX, config.maxX, config.minY, config.maxY}) {
        if (!std::isfinite(x.value())) throw std::invalid_argument{"Vision field bounds must be finite"};
    }
    if (config.minX >= config.maxX || config.minY >= config.maxY ||
        !Nonnegative(config.maxMegaTag2YawRate.value()) || !Nonnegative(config.maxSingleTagAmbiguity) ||
        config.maxSingleTagAmbiguity > 1 || !Nonnegative(config.maxSingleTagDistance.value()) ||
        !Nonnegative(config.maxMultiTagDistance.value()) || !Nonnegative(config.minTagArea) ||
        !Positive(config.maxMeasurementAge.value()) || !Nonnegative(config.futureTimestampTolerance.value()) ||
        !Positive(config.baseXYStdDev.value()) || !Positive(config.minXYStdDev.value()) ||
        !Positive(config.baseThetaStdDev.value() * 0.1) || !Positive(config.ignoredThetaStdDev.value())) {
        throw std::invalid_argument{"Invalid vision pose filter configuration"};
    }
}

VisionFilterResult VisionPoseFilter::Evaluate(const VisionInputs& inputs, turns_per_second_t yawRate,
                                              VisionFilterMode mode, second_t now) {
    if (!inputs.connected) return Reject(Reason::Disconnected);
    const bool headingSeed = mode == VisionFilterMode::DisabledHeadingSeed;
    if (!std::isfinite(now.value()) || (!headingSeed && !std::isfinite(yawRate.value()))) {
        return Reject(Reason::NonFinite);
    }
    const auto accept = [&](const auto& estimate, VisionSource source) -> VisionFilterResult {
        const double distance = estimate.avgTagDistance.value();
        const double scale = distance * distance / estimate.tagCount;
        const double xy = std::max(config.minXYStdDev.value(), config.baseXYStdDev.value() * scale);
        const double theta = headingSeed ? config.baseThetaStdDev.value() * std::max(0.1, scale) :
                                           config.ignoredThetaStdDev.value();
        if (!Positive(xy) || !Positive(theta)) return Reject(Reason::NonFinite);
        lastAcceptedTimestamp = estimate.timestamp;
        return {VisionMeasurement{estimate.pose, estimate.timestamp, xy, theta, source}, Reason::None};
    };

    if (!headingSeed) {
        const auto& estimate = inputs.megaTag2;
        if (estimate.tagCount < 0 || (estimate.tagCount == 0 && !Nonnegative(estimate.timestamp.value()))) {
            return Reject(Reason::MalformedMegaTag2);
        }
        if (std::abs(yawRate.value()) > config.maxMegaTag2YawRate.value()) {
            return Reject(Reason::ExcessiveYawRate);
        }
        const auto reason = Validate(estimate, false, now, lastAcceptedTimestamp, config);
        if (reason == Reason::None) return accept(estimate, VisionSource::MegaTag2);
        if (!config.allowMegaTag1Fallback ||
            (reason != Reason::NoTags && reason != Reason::StaleTimestamp)) {
            return Reject(reason);
        }
    }
    const auto reason = Validate(inputs.megaTag1, headingSeed, now, lastAcceptedTimestamp, config);
    return reason == Reason::None ? accept(inputs.megaTag1, VisionSource::MegaTag1) : Reject(reason);
}

}  // namespace chargerlib