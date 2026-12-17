#pragma once

#include "chargerlib/core/GyroIO.hpp"
#include "wpi/units/time.hpp"

namespace chargerlib {

class GyroIOSim final : public GyroIO {
public:
    void UpdateInputs(GyroInputs& out) const override;
    void ResetYaw(wpi::units::turn_t yaw) override;
    void SetYawRate(wpi::units::turns_per_second_t rate);
    void SetTilt(wpi::units::turn_t pitch, wpi::units::turn_t roll);
    void Step(wpi::units::second_t dt);
    void SetConnected(bool connected) { inputs.connected = connected; }

private:
    GyroInputs inputs{.connected = true};
    mutable GyroInputs cache;
};

}  // namespace chargerlib