#pragma once
#include "chargerlib/core/DigitalSensorIO.hpp"
#include "chargerlib/vendors/ctre/detail/ConnectedSample.hpp"
#include "ctre/phoenix6/CANdi.hpp"

namespace chargerlib::ctre {
/// Reads one digital input on a shared CANdi.
class CANdiDigitalIO final : public DigitalSensorIO {
public:
    /// Physical CANdi switch input.
    enum class Channel { S1, S2 };
    /// Keep the CANdi alive and select the channel and optional inversion.
    CANdiDigitalIO(::ctre::phoenix6::hardware::CANdi& device, Channel pin, bool inverted = false)
        : signal{pin == Channel::S1 ? device.GetS1Closed(false) : device.GetS2Closed(false)},
          inverted{inverted} {}
    /// Read the configured closed state and report signal health.
    void UpdateInputs(DigitalSensorInputs& out) const override {
        const bool ok = signal.Refresh().GetStatus().IsOK() && detail::Fresh(signal);
        out = {ok && (signal.GetValue() != inverted), ok};
    }
private:
    ::ctre::phoenix6::StatusSignal<bool>& signal;
    bool inverted;
};
}
