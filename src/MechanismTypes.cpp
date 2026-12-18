#include "chargerlib/mechanisms/MechanismTypes.hpp"

#include <cmath>
#include <stdexcept>
#include <string_view>

namespace chargerlib {
namespace {
void ValidateRoot(std::string_view root) {
    if (root.size() < 2 || root.front() != '/' || root.back() == '/' ||
        root.find("//") != root.npos || root.find('\0') != root.npos) {
        throw std::invalid_argument{"Mechanism telemetry root must be a nonempty absolute topic path"};
    }
}

void ValidatePositive(double first, double second) {
    if (!std::isfinite(first) || !std::isfinite(second) || first <= 0.0 || second <= 0.0) {
        throw std::invalid_argument{"Profile constraints must be positive and finite"};
    }
}

void ValidateTolerance(double value) {
    if (!std::isfinite(value) || value < 0.0) {
        throw std::invalid_argument{"Mechanism tolerance must be nonnegative and finite"};
    }
}

void ValidateLimits(double low, double high) {
    if (!std::isfinite(low) || !std::isfinite(high) || !(low < high) || !std::isfinite(high - low)) {
        throw std::invalid_argument{"Mechanism limits must describe a positive finite range"};
    }
}
}  // namespace

void ProfileConstraints::Validate() const { ValidatePositive(maxVelocity.value(), maxAcceleration.value()); }
void LinearProfileConstraints::Validate() const { ValidatePositive(maxVelocity.value(), maxAcceleration.value()); }

void RollerConfig::Validate() const {
    ValidateRoot(telemetryRoot);
    ValidateTolerance(velocityTolerance.value());
}

void PivotConfig::Validate() const {
    ValidateRoot(telemetryRoot);
    ValidateLimits(minPosition.value(), maxPosition.value());
    ValidateTolerance(positionTolerance.value());
    if (exponentialProfile) exponentialProfile->Validate();
    else constraints.Validate();
    ValidateTolerance(continuityTolerance.value());
    ValidateTolerance(absoluteTolerance.value());
    if (!std::isfinite(absoluteZeroOffset.value())) {
        throw std::invalid_argument{"Absolute zero offset must be finite"};
    }
}

void LinearConfig::Validate() const {
    ValidateRoot(telemetryRoot);
    ValidateLimits(minPosition.value(), maxPosition.value());
    ValidateTolerance(positionTolerance.value());
    if (exponentialProfile) exponentialProfile->Validate();
    else constraints.Validate();
    if (!std::isfinite(metersPerTurn.value()) || metersPerTurn.value() <= 0.0 ||
        !std::isfinite(minPosition.value() / metersPerTurn.value()) ||
        !std::isfinite(maxPosition.value() / metersPerTurn.value())) {
        throw std::invalid_argument{"Meters per output turn must be positive and finite with representable limits"};
    }
}
}  // namespace chargerlib