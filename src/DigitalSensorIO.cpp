#include "chargerlib/core/DigitalSensorIO.hpp"

namespace chargerlib {

DigitalSensorIODIO::DigitalSensorIODIO(int channel, bool inverted)
    : input{channel}, inverted{inverted} {}

void DigitalSensorIODIO::UpdateInputs(DigitalSensorInputs& out) const {
    out = {input.Get() != inverted, true};
}

void DigitalSensorIOSim::SetTriggered(bool triggered) { inputs.triggered = triggered; }
void DigitalSensorIOSim::SetConnected(bool connected) { inputs.connected = connected; }
void DigitalSensorIOSim::UpdateInputs(DigitalSensorInputs& out) const { out = inputs; }

}  // namespace chargerlib