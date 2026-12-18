#include "chargerlib/core/LqrController.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "wpi/math/controller/LinearQuadraticRegulator.hpp"

namespace chargerlib {
using namespace wpi::units;

LqrController LqrController::Velocity(double kv, double ka, double qv, double r,
                                      second_t dt, volt_t limit) {
    return {false, kv, ka, 1, qv, r, dt, limit};
}

LqrController LqrController::Position(double kv, double ka, double qp, double qv, double r,
                                      second_t dt, volt_t limit) {
    return {true, kv, ka, qp, qv, r, dt, limit};
}

LqrController::LqrController(bool position, double kv, double ka, double qp, double qv,
                             double r, second_t dt, volt_t limit)
    : positionMode{position}, kV{kv}, kA{ka}, qPos{qp}, qVel{qv}, rVolts{r}, maximum{limit.value()} {
    for (double x : {ka, qp, qv, r, maximum})
        if (!std::isfinite(x) || x <= 0) throw std::invalid_argument{"Invalid LQR parameter"};
    if (kv < 0 || !std::isfinite(kv / ka) || !std::isfinite(1 / ka))
        throw std::invalid_argument{"Invalid LQR plant"};
    UpdateLatencyCompensation(dt, second_t{});
}

void LqrController::UpdateLatencyCompensation(second_t dt, second_t delay) {
    if (!std::isfinite(dt.value()) || dt.value() <= 0 || delay.value() < 0 ||
        !std::isfinite(delay.value() / dt.value())) throw std::invalid_argument{"Invalid LQR timing"};
    auto design = [&]<int N>(wpi::math::Matrixd<N, N> a, wpi::math::Matrixd<N, 1> b,
                              wpi::util::array<double, N> tolerance) {
        using Regulator = wpi::math::LinearQuadraticRegulator<N, 1>;
        wpi::math::LinearSystem<N, 1, N> plant{a, b, a.Identity(), b.Zero()};
        Regulator regulator{plant, tolerance, typename Regulator::InputArray{rVolts}, dt};
        if (delay.value() > 0) regulator.LatencyCompensate(plant, dt, delay);
        if (!regulator.K().allFinite()) throw std::invalid_argument{"Invalid LQR gain"};
        positionGain = positionMode ? regulator.K(0, 0) : 0;
        velocityGain = regulator.K(0, N - 1);
    };
    if (positionMode) {
        design.operator()<2>(wpi::math::Matrixd<2, 2>{{0., 1.}, {0., -kV / kA}},
            wpi::math::Matrixd<2, 1>{0., 1 / kA}, wpi::util::array<double, 2>{qPos, qVel});
    } else {
        design.operator()<1>(wpi::math::Matrixd<1, 1>{-kV / kA},
            wpi::math::Matrixd<1, 1>{1 / kA}, wpi::util::array<double, 1>{qVel});
    }
}

volt_t LqrController::Calculate(double measured, double reference) const {
    return positionMode ? Calculate({measured, 0}, {reference, 0})
                        : Calculate({0, measured}, {0, reference});
}

volt_t LqrController::Calculate(State measured, State reference) const {
    // With no next trajectory point, constant-speed plant inversion is exactly kV*v.
    const double u = positionGain * (reference.position - measured.position) +
                     velocityGain * (reference.velocity - measured.velocity) + kV * reference.velocity;
    return volt_t{std::isfinite(u) ? std::clamp(u, -maximum, maximum) : 0.};
}
}  // namespace chargerlib