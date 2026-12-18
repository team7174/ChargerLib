#pragma once
#include "chargerlib/core/MotorIO.hpp"

namespace chargerlib {
/// Output-frame travel, proportional voltage per turn and tracking tolerance.
struct AxisControl {
    wpi::units::turn_t minimum{-0.5}, maximum{0.5};
    decltype(PositionGains::kP) kP{12};
    wpi::units::turn_t tolerance{0.005};
};
namespace detail { class MotorPair; }
}  // namespace chargerlib