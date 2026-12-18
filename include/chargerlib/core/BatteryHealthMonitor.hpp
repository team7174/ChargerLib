#pragma once
#include <optional>
#include "wpi/units/current.hpp"
#include "wpi/units/voltage.hpp"
#include "wpi/util/Alert.hpp"

namespace chargerlib {
/// Filtered battery estimates since startup; negative values mean not yet measured.
struct BatteryHealth {
    double restingVolts = -1, estimatedInternalResistanceOhms = -1, minVoltage = -1;
    bool weakBattery = false;
};

/// Estimates pack plus wiring resistance from adjacent load steps.
class BatteryHealthMonitor {
public:
    /// Configure minimum step, resistance warning and loaded voltage floor.
    explicit BatteryHealthMonitor(wpi::units::ampere_t step = wpi::units::ampere_t{15},
                                  double maxOhms = 0.035,
                                  wpi::units::volt_t floor = wpi::units::volt_t{9});
    /// Invalid pairs break history without clearing an existing fault.
    BatteryHealth Update(wpi::units::volt_t voltage, wpi::units::ampere_t current);
    /// Return the current MEDIUM alert state.
    bool AlertActive() const { return weak.Get(); }
private:
    double stepAmps, limit, sagVolts;
    std::optional<double> previousAmps;
    double previousVolts = 0;
    BatteryHealth health;
    wpi::util::Alert weak{"ChargerLib", "Battery", "Weak battery or excessive wiring resistance",
                          wpi::util::Alert::Level::MEDIUM};
};
}