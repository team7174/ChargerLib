#pragma once
#include <optional>
#include "wpi/math/kinematics/SwerveModulePosition.hpp"

namespace chargerlib {
/// One independent accumulator per module. Angles are robot-relative.
class TiltScaledOdometry {
    using Wheel = wpi::math::SwerveModulePosition;
public:
    /// Project a signed wheel delta, adjusting steering for unequal X/Y scale.
    static std::optional<Wheel> ProjectDelta(Wheel delta, wpi::units::radian_t pitch,
                                             wpi::units::radian_t roll);
    /// Convert cumulative raw travel to cumulative projected travel. Invalid data clears history.
    std::optional<Wheel> Update(Wheel raw, wpi::units::radian_t pitch, wpi::units::radian_t roll);
    /// Seed both distances from the next reading (also pass it to the pose estimator reset).
    void Reset() { previous.reset(); }
private:
    std::optional<wpi::units::meter_t> previous;
    wpi::units::meter_t corrected{};
};
}  // namespace chargerlib