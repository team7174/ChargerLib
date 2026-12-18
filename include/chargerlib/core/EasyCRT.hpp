#pragma once
#include <optional>
#include "wpi/units/angle.hpp"

namespace chargerlib {
/// Combines two healthy, zero-corrected pinion readings into output turns.
class EasyCRT {
    using Angle = wpi::units::turn_t;
public:
    /// Supply positive tooth counts and common gear turns per output turn.
    EasyCRT(int commonTeeth, int pinionA, int pinionB, double commonTurnsPerOutput = 1);
    /// Return the repeat interval in output turns.
    Angle Period() const { return Angle{period}; }
    /// Solve modulo the period using consistent travel signs; ambiguous ties return nullopt.
    std::optional<Angle> Solve(Angle a, Angle b) const;
    /// Choose the cycle nearest the range midpoint and clamp; travel must be shorter than one
    /// period.
    std::optional<Angle> Solve(Angle a, Angle b, Angle minimum, Angle maximum) const;
private:
    int first, second, divisor;
    double teethPerTurn, period;
    long long inverse = 0;
};
}  // namespace chargerlib