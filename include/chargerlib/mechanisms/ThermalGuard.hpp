#pragma once

#include "chargerlib/core/MotorIO.hpp"
#include "chargerlib/core/StructLogger.hpp"
#include "wpi/util/Alert.hpp"

namespace chargerlib::detail {
/// Shared thermal interlock; callers discard their command whenever blocked.
class ThermalGuard {
public:
    /// Register an alert and separate fault signal only for protected motors.
    ThermalGuard(const MotorConfig& config, const std::string& root, wpi::log::DataLog& log,
                 wpi::nt::NetworkTableInstance nt)
        : cutoff{config.thermalCutoff}, margin{config.thermalResumeMargin} {
        config.Validate();
        if (cutoff) {
            alert.emplace("ChargerLib", root, "Motor thermal cutoff", wpi::util::Alert::Level::MEDIUM);
            signal.emplace(root + "/ThermalTripped", log, nt);
        }
    }
    /// Clear any outstanding warning when the mechanism goes away.
    ~ThermalGuard() { if (alert) alert->Set(false); }
    /// Report the latched warning, independent of command mode.
    bool Tripped() const { return alert && alert->Get(); }
    /// Fail closed on invalid temperature. Recovery requires a new eligible request.
    bool Update(const MotorInputs& inputs, bool requested) {
        if (!cutoff) return false;
        if (inputs.connected) {
            const double temperature = inputs.temperature.value();
            if (!std::isfinite(temperature) || temperature >= cutoff->value()) alert->Set(true);
            else if (requested && temperature < cutoff->value() - margin.value()) alert->Set(false);
        }
        signal->Log(Tripped());
        return Tripped();
    }
private:
    std::optional<wpi::units::celsius_t> cutoff;
    wpi::units::celsius_t margin;
    std::optional<wpi::util::Alert> alert;
    std::optional<StructLogger<bool>> signal;
};
}  // namespace chargerlib::detail