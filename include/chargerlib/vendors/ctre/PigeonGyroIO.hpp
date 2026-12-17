#pragma once

#include <cmath>
#include <stdexcept>

#include "chargerlib/core/GyroIO.hpp"
#include "chargerlib/vendors/ctre/detail/ConnectedSample.hpp"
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
        out = sample.Poll(true, [&] {
            return BaseStatusSignal::RefreshAll(false, yaw, pitch, roll, yawRate).IsOK() &&
                   BaseStatusSignal::IsAllGood(yaw, pitch, roll, yawRate) &&
                   detail::Fresh(yaw) && detail::Fresh(pitch) && detail::Fresh(roll) && detail::Fresh(yawRate) &&
                   detail::FiniteSignals(yaw, pitch, roll, yawRate);
        }, [&] { return GyroInputs{yaw.GetValue(), pitch.GetValue(), roll.GetValue(), yawRate.GetValue()}; });
    }

    void ResetYaw(wpi::units::turn_t target) override {
        if (!std::isfinite(wpi::units::degree_t{target}.value())) {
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
    mutable detail::ConnectedSample<GyroInputs> sample;
};

}  // namespace chargerlib::ctre