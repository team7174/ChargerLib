#pragma once
#include <algorithm>
#include "chargerlib/core/ConnectionAlertMonitor.hpp"
#include "chargerlib/core/UnitMetadata.hpp"
#include "chargerlib/mechanisms/AxisControl.hpp"
#include "chargerlib/mechanisms/ThermalGuard.hpp"
#include "wpi/driverstation/RobotState.hpp"
#include "wpi/nt/DoubleTopic.hpp"

namespace chargerlib::detail {
/// Internal two-axis safety and telemetry boundary. Ratios apply only to the mixer.
class MotorPair {
    using Turn = wpi::units::turn_t;
    using Volt = wpi::units::volt_t;
    struct Signal {
        wpi::log::DoubleLogEntry entry;
        wpi::nt::DoublePublisher publisher;
        Signal(const std::string& path, std::string_view unit, wpi::log::DataLog& log,
               wpi::nt::NetworkTableInstance nt)
            : entry{log, path, UnitMetadata::Json(unit)},
              publisher{UnitMetadata::Publish(nt.GetDoubleTopic(path), unit)} {}
        ~Signal() { entry.Finish(); }
        void Write(double x) { entry.Append(x); publisher.Set(x); }
    };
    struct Channel {
        MotorIO& motor;
        AxisControl axis;
        std::string name;
        ThermalGuard guard;
        StructLogger<MotorInputs> snapshot;
        Signal measured, target, volts;
        MotorInputs sample;
        Turn goal{};
        Channel(MotorIO& io, AxisControl control, const std::string& motorPath,
                const std::string& axisPath, wpi::log::DataLog& log, wpi::nt::NetworkTableInstance nt)
            : motor{io}, axis{control}, name{motorPath}, guard{io.GetMotorConfig(), name, log, nt},
              snapshot{name + "/Inputs", log, nt}, measured{axisPath + "/Position", "turn", log, nt},
              target{axisPath + "/Goal", "turn", log, nt}, volts{name + "/Command", "V", log, nt} {
            if (!std::isfinite(axis.minimum.value()) || !std::isfinite(axis.maximum.value()) ||
                axis.minimum >= axis.maximum || !std::isfinite(axis.tolerance.value()) ||
                axis.tolerance.value() < 0 || !std::isfinite(axis.kP.value()) || axis.kP.value() <= 0)
                throw std::invalid_argument{"Invalid axis control"};
        }
        bool Read(ConnectionAlertMonitor& alerts) {
            sample = {};
            motor.UpdateInputs(sample);
            alerts.Update(name, sample.connected);
            snapshot.Log(sample);
            return sample.connected && std::isfinite(sample.position.value()) &&
                   std::isfinite(sample.velocity.value()) && std::isfinite(sample.temperature.value()) &&
                   std::isfinite(sample.currentDraw.value()) && std::isfinite(sample.appliedVoltage.value());
        }
        double Demand(Turn position) const { return axis.kP.value() * (goal - position).value(); }
    };
public:
    struct Coordinates { Turn a, b; };
    MotorPair(MotorIO& first, MotorIO& second, AxisControl x, AxisControl y, Volt limit,
              const std::string& root, wpi::log::DataLog& log, wpi::nt::NetworkTableInstance nt,
              std::optional<std::pair<double, double>> ratios = std::nullopt)
        : a{first, x, root + (ratios ? "/Left" : "/Shoulder"), root + (ratios ? "/Tilt" : "/Shoulder"), log, nt},
          b{second, y, root + (ratios ? "/Right" : "/Elbow"), root + (ratios ? "/Twist" : "/Elbow"), log, nt},
          maximum{limit.value()}, mixer{ratios}, active{root + "/Active", log, nt},
          fault{root + "/Fault", log, nt}, reached{root + "/AtGoal", log, nt} {
        if (&first == &second || maximum <= 0 || !std::isfinite(maximum) ||
            (mixer && (!std::isfinite(mixer->first) || !std::isfinite(mixer->second) ||
                       mixer->first == 0 || mixer->second == 0)))
            throw std::invalid_argument{"Invalid motor pair"};
    }
    ~MotorPair() { Stop(); }
    Coordinates Decode(Turn left, Turn right) const {
        if (!mixer) return {left, right};
        const auto l = left / mixer->first, r = right / mixer->second;
        return {(l + r) / 2., (l - r) / 2.};
    }
    bool Set(Turn x, Turn y) {
        if (wpi::RobotState::IsDisabled() || !std::isfinite(x.value()) || !std::isfinite(y.value()) ||
            (!mixer && (x < a.axis.minimum || x > a.axis.maximum || y < b.axis.minimum || y > b.axis.maximum))) {
            Stop();
            return false;
        }
        a.goal = std::clamp(x, a.axis.minimum, a.axis.maximum);
        b.goal = std::clamp(y, b.axis.minimum, b.axis.maximum);
        a.target.Write(a.goal.value());
        b.target.Write(b.goal.value());
        requested = true;
        settled = false;
        active.Log(true);
        reached.Log(false);
        return true;
    }
    void Stop() {
        requested = settled = false;
        a.motor.Disable();
        b.motor.Disable();
        a.volts.Write(0);
        b.volts.Write(0);
        active.Log(false);
        reached.Log(false);
    }
    bool AtGoal() const { return settled && !wpi::RobotState::IsDisabled(); }
    std::optional<Coordinates> feedback;
    void Periodic() {
        const bool firstOk = a.Read(alerts);
        const bool secondOk = b.Read(alerts);
        const auto [x, y] = Decode(a.sample.position, b.sample.position);
        const bool valid = firstOk && secondOk && std::isfinite(x.value()) && std::isfinite(y.value());
        const bool run = valid && requested && !wpi::RobotState::IsDisabled();
        const bool hotA = a.guard.Update(a.sample, run);
        const bool hotB = b.guard.Update(b.sample, run);
        feedback.reset();
        if (valid && !hotA && !hotB) {
            feedback = Coordinates{x, y};
            a.measured.Write(x.value());
            b.measured.Write(y.value());
        }
        if (!run || !feedback) {
            Stop();
            fault.Log(!feedback);
            return;
        }
        double u = a.Demand(x), v = b.Demand(y);
        if (mixer) {
            const double left = (u + v) * mixer->first;
            v = (u - v) * mixer->second;
            u = left;
        }
        if (!std::isfinite(u) || !std::isfinite(v)) {
            Stop();
            fault.Log(true);
            return;
        }
        // Scale together: clipping just one shaft would introduce motion on the other axis.
        const double scale = maximum / std::max({maximum, std::abs(u), std::abs(v)});
        u = std::clamp(u * scale, -maximum, maximum);
        v = std::clamp(v * scale, -maximum, maximum);
        a.motor.SetVoltage(Volt{u});
        b.motor.SetVoltage(Volt{v});
        a.volts.Write(u);
        b.volts.Write(v);
        settled = std::abs((x - a.goal).value()) <= a.axis.tolerance.value() &&
                  std::abs((y - b.goal).value()) <= b.axis.tolerance.value();
        active.Log(true);
        reached.Log(settled);
        fault.Log(false);
    }
private:
    Channel a, b;
    double maximum;
    std::optional<std::pair<double, double>> mixer;
    ConnectionAlertMonitor alerts;
    StructLogger<bool> active, fault, reached;
    bool requested = false, settled = false;
};
}  // namespace chargerlib::detail