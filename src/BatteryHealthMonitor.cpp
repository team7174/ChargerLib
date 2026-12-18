#include "chargerlib/core/BatteryHealthMonitor.hpp"
#include <cmath>
#include <stdexcept>

namespace chargerlib {
BatteryHealthMonitor::BatteryHealthMonitor(wpi::units::ampere_t step, double maxOhms,
                                           wpi::units::volt_t floor)
    : stepAmps{step.value()}, limit{maxOhms}, sagVolts{floor.value()} {
    for (double x : {stepAmps, limit, sagVolts})
        if (!std::isfinite(x) || x <= 0) throw std::invalid_argument{"Invalid battery threshold"};
}

BatteryHealth BatteryHealthMonitor::Update(wpi::units::volt_t voltage, wpi::units::ampere_t current) {
    const double v = voltage.value(), i = current.value();
    if (!(v > 0 && v <= 16 && i >= 0 && i <= 1000)) {
        previousAmps.reset();
        return health;
    }
    if (health.minVoltage < 0 || v < health.minVoltage) health.minVoltage = v;
    auto& r = health.estimatedInternalResistanceOhms;
    if (previousAmps && std::abs(i - *previousAmps) >= stepAmps) {
        const double sample = (previousVolts - v) / (i - *previousAmps);
        if (sample >= 0.001 && sample <= 0.1 && v + i * sample <= 16)
            r = r < 0 ? sample : std::lerp(r, sample, 0.2);
    }
    previousVolts = v;
    previousAmps = i;
    const double resting = r < 0 ? v : v + i * r;
    if ((r >= 0 || i <= 5) && resting <= 16)
        health.restingVolts = health.restingVolts < 0 ? resting : std::lerp(health.restingVolts, resting, 0.1);
    health.weakBattery = r > limit || (v < sagVolts && i >= 5 && i <= 120);
    weak.Set(health.weakBattery);
    return health;
}
}