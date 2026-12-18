#pragma once

#include "chargerlib/core/GyroIO.hpp"
#include "wpi/units/time.hpp"

namespace chargerlib {

/// Integrates a supplied yaw rate while allowing independent tilt injection.
class GyroIOSim final : public GyroIO {
public:
    /// Fill the sensor snapshot; check connected before using the readings.
    void UpdateInputs(GyroInputs& out) const override;
    /// Set the yaw reference in turns.
    void ResetYaw(wpi::units::turn_t yaw) override;
    /// Set the signed integration rate in turns/s.
    void SetYawRate(wpi::units::turns_per_second_t rate);
    /// Set pitch and roll in turns.
    void SetTilt(wpi::units::turn_t pitch, wpi::units::turn_t roll);
    /// Integrate yaw over the elapsed interval in seconds.
    void Step(wpi::units::second_t dt);
    /// Inject a disconnect or restore connectivity for recovery tests.
    void SetConnected(bool connected) { inputs.connected = connected; }

private:
    GyroInputs inputs{.connected = true};
    mutable GyroInputs cache;
};

}  // namespace chargerlib