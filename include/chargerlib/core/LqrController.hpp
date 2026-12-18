#pragma once
#include "wpi/units/time.hpp"
#include "wpi/units/voltage.hpp"

namespace chargerlib {
/// Discrete LQR for V = kV v + kA a. Use meters or turns consistently throughout.
class LqrController {
public:
    /// Position and velocity in the plant's coordinate and coordinate/second.
    struct State { double position, velocity; };
    /// Build velocity feedback from positive error and effort tolerances.
    static LqrController Velocity(double kV, double kA, double qVel, double rVolts,
        wpi::units::second_t dt, wpi::units::volt_t maxVoltage = wpi::units::volt_t{12});
    /// Build full-state feedback with an additional position tolerance.
    static LqrController Position(double kV, double kA, double qPos, double qVel, double rVolts,
        wpi::units::second_t dt, wpi::units::volt_t maxVoltage = wpi::units::volt_t{12});
    /// Track speed, or position with zero velocity for a position controller.
    wpi::units::volt_t Calculate(double measured, double reference) const;
    /// Track both states with constant-velocity feedforward; invalid samples give zero.
    wpi::units::volt_t Calculate(State measured, State reference) const;
    /// Rebuild nominal gains before applying delay, so repeated calls do not compound.
    void UpdateLatencyCompensation(wpi::units::second_t dt, wpi::units::second_t inputDelay);
private:
    LqrController(bool position, double kv, double ka, double qp, double qv, double r,
                  wpi::units::second_t dt, wpi::units::volt_t limit);
    bool positionMode;
    double kV, kA, qPos, qVel, rVolts, maximum;
    double positionGain = 0, velocityGain = 0;
};
}  // namespace chargerlib