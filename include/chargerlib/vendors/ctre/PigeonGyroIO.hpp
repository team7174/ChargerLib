#pragma once

#include <cmath>
#include <stdexcept>

#include "chargerlib/core/GyroIO.hpp"
#include "ctre/phoenix6/CANBus.hpp"
#include "ctre/phoenix6/Pigeon2.hpp"
#include "ctre/phoenix6/StatusSignal.hpp"
#include "wpi/system/DataLogManager.hpp"

namespace chargerlib::ctre {

class PigeonGyroIO final : public GyroIO {
public:
    PigeonGyroIO(int deviceId, ::ctre::phoenix6::CANBus bus) : pigeon{deviceId, bus} {}
    PigeonGyroIO(const PigeonGyroIO&) = delete;
    PigeonGyroIO& operator=(const PigeonGyroIO&) = delete;

    void UpdateInputs(GyroInputs& out) const override {
        using ::ctre::phoenix6::BaseStatusSignal;
        const auto status = BaseStatusSignal::RefreshAll(false, yaw, pitch, roll, yawRate);
        if (status.IsOK() && BaseStatusSignal::IsAllGood(yaw, pitch, roll, yawRate)) {
            inputs = {yaw.GetValue(), pitch.GetValue(), roll.GetValue(), yawRate.GetValue()};
        }
        out = inputs;
    }

    void ResetYaw(wpi::units::turn_t target) override {
        if (!std::isfinite(target.value())) {
            throw std::invalid_argument{"Pigeon yaw must be finite"};
        }
        if (!pigeon.SetYaw(wpi::units::degree_t{target}, wpi::units::second_t{0.1}).IsOK()) {
            wpi::DataLogManager::Log("ChargerLib: Pigeon2 yaw reset failed");
        }
    }

private:
    ::ctre::phoenix6::hardware::Pigeon2 pigeon;
    decltype(pigeon.GetYaw(false)) yaw = pigeon.GetYaw(false);
    decltype(pigeon.GetPitch(false)) pitch = pigeon.GetPitch(false);
    decltype(pigeon.GetRoll(false)) roll = pigeon.GetRoll(false);
    decltype(pigeon.GetAngularVelocityZWorld(false)) yawRate = pigeon.GetAngularVelocityZWorld(false);
    mutable GyroInputs inputs;
};

}  // namespace chargerlib::ctre