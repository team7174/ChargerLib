#include "chargerlib/core/EasyCRT.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace chargerlib {
EasyCRT::EasyCRT(int common, int a, int b, double ratio)
    : first{a}, second{b}, teethPerTurn{common * ratio} {
    if (common <= 0 || a <= 0 || b <= 0 || !std::isfinite(teethPerTurn) || teethPerTurn <= 0)
        throw std::invalid_argument{"Invalid CRT gearing"};
    divisor = std::gcd(a, b);
    period = static_cast<double>(a / divisor) * b / teethPerTurn;
    if (!std::isfinite(period) || period <= 0) throw std::invalid_argument{"Invalid CRT period"};
    // Extended Euclid: inverse of the reduced first pinion modulo the second.
    long long x = a / divisor, y = b / divisor, next = 0;
    inverse = 1;
    while (y) {
        const auto q = x / y;
        x -= q * y;
        inverse -= q * next;
        std::swap(x, y);
        std::swap(inverse, next);
    }
}

std::optional<EasyCRT::Angle> EasyCRT::Solve(Angle a, Angle b) const {
    if (!std::isfinite(a.value()) || !std::isfinite(b.value())) return std::nullopt;
    const double left = std::remainder(a.value(), 1.) * first;
    const double right = std::remainder(b.value(), 1.) * second;
    // Equal tooth travel: left + k*first = right + j*second.
    const double delta = (right - left) / divisor;
    const auto steps = std::llround(delta);
    const double residual = delta - static_cast<double>(steps);
    if (std::abs(residual) >= 0.5 - 1e-12) return std::nullopt;
    const auto k = (steps * inverse) % (second / divisor);
    const double teeth = left + static_cast<double>(k) * first + residual * divisor / 2;
    double result = std::fmod(teeth / teethPerTurn, period);
    if (result < 0) result += period;
    return Angle{result >= period ? 0 : result};
}

std::optional<EasyCRT::Angle> EasyCRT::Solve(Angle a, Angle b, Angle low, Angle high) const {
    const auto value = Solve(a, b);
    const double width = (high - low).value();
    if (!value || !std::isfinite(width) || width < 0 || width >= period) return std::nullopt;
    const double center = std::midpoint(low.value(), high.value());
    const double offset = std::remainder(value->value() - std::remainder(center, period), period);
    if (!std::isfinite(offset)) return std::nullopt;
    return std::clamp(Angle{center + offset}, low, high);
}
}  // namespace chargerlib