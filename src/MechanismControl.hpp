#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "chargerlib/core/MotorIO.hpp"

namespace chargerlib::detail {

template <typename Config>
Config Validated(Config config) {
    config.Validate();
    return config;
}

template <typename Unit>
bool Finite(Unit value) { return std::isfinite(value.value()); }

template <typename Mechanism, typename Unit>
void RequireFinite(Mechanism& mechanism, Unit value) {
    if (!Finite(value)) {
        mechanism.Stop();
        throw std::invalid_argument{"Mechanism command must be finite"};
    }
}

template <typename Mechanism, typename Constraints>
void ValidateConstraints(Mechanism& mechanism, const Constraints& limits) {
    try {
        limits.Validate();
    } catch (const std::invalid_argument&) {
        mechanism.Stop();
        throw;
    }
}

inline bool HasFeedback(const MotorInputs& inputs) {
    return inputs.connected && Finite(inputs.position) && Finite(inputs.velocity);
}

template <typename Unit>
bool Within(Unit measured, Unit target, Unit tolerance) {
    return Finite(tolerance) && tolerance.value() >= 0.0 &&
           std::abs((measured - target).value()) <= tolerance.value();
}

template <typename Position>
wpi::units::volt_t GuardVoltage(wpi::units::volt_t voltage, Position measured, Position low, Position high) {
    if ((measured <= low && voltage.value() < 0.0) || (measured >= high && voltage.value() > 0.0)) {
        return {};
    }
    return voltage;
}

template <typename Profile, typename Position, typename Constraints, typename Model>
typename Profile::State ProfileReference(Position low, Position high, Position goal,
        const Constraints& limits, typename Profile::State measured,
        const typename Profile::State* previous, wpi::units::second_t dt, const Model* model) {
    auto next = measured;
    if (previous && model) {
        using Exponential = typename Model::Profile;
        const Exponential profile{{model->maxVoltage, model->kV, model->kA}};
        const auto result = profile.Calculate(dt, {previous->position, previous->velocity}, {goal, {}});
        next = {result.position, result.velocity};
    } else if (previous) {
        const auto velocity = previous->velocity;
        // Handle the over-cap recovery segment explicitly so it uses the new
        // acceleration and we can enforce position limits before resuming.
        if (std::abs(velocity.value()) > limits.maxVelocity.value()) {
            const auto cap = std::copysign(limits.maxVelocity.value(), velocity.value());
            const auto brakeTime = (std::abs(velocity.value()) - limits.maxVelocity.value()) /
                                   limits.maxAcceleration.value();
            const auto braking = std::min(dt.value(), brakeTime);
            next.velocity = decltype(next.velocity){velocity.value() -
                std::copysign(limits.maxAcceleration.value() * braking, velocity.value())};
            next.position = previous->position + (velocity + next.velocity) * (wpi::units::second_t{braking} / 2.0);
            if (brakeTime < dt.value() && next.position > low && next.position < high) {
                next.velocity = decltype(next.velocity){cap};
                next = Profile{{limits.maxVelocity, limits.maxAcceleration}}.Calculate(
                    wpi::units::second_t{dt.value() - braking}, next, {goal, {}});
            }
        } else {
            next = Profile{{limits.maxVelocity, limits.maxAcceleration}}.Calculate(dt, *previous, {goal, {}});
        }
    }
    if (Finite(next.position) && Finite(next.velocity)) {
        next.position = std::clamp(next.position, low, high);
        if ((next.position == low && next.velocity.value() < 0.0) ||
            (next.position == high && next.velocity.value() > 0.0)) {
            next.velocity = {};
        }
    }
    return next;
}
}  // namespace chargerlib::detail