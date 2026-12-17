#pragma once
#include <optional>
#include "wpi/units/angle.hpp"

namespace chargerlib {
class EasyCRT {
    using Angle = wpi::units::turn_t;
public:
    EasyCRT(int commonTeeth, int pinionA, int pinionB, double commonTurnsPerOutput = 1);
    Angle Period() const { return Angle{period}; }
    std::optional<Angle> Solve(Angle a, Angle b) const;
    std::optional<Angle> Solve(Angle a, Angle b, Angle minimum, Angle maximum) const;
private:
    int first, second, divisor;
    double teethPerTurn, period;
    long long inverse = 0;
};
}  // namespace chargerlib