# ChargerLib

ChargerLib is a C++23 library for FRC SystemCore and Desktop Sim. Choose your motor and sensors at the robot boundary; the same mechanism class runs on either backend.

| Layer | Responsibility |
| --- | --- |
| `core` | WPILib-only IO contracts, simulation, battery load aggregation, struct logging, and vision |
| `vendors/ctre` | Header-only Phoenix 6 adapters (Talon FX, CANcoder, CANrange, Pigeon) |
| `vendors/rev` | Header-only REVLib SPARK MAX and Flex adapters |
| `mechanisms` | WPILib-only roller control, angular/linear profiles, limits, telemetry, and visualization |

Verified with WPILib/GradleRIO **2027.0.0-alpha-8**, CTRE Phoenix 6 **26.70.0-alpha-2**, and REVLib **2027.0.0-alpha-9** in Desktop Debug and Release tests and SystemCore Debug and Release cross-builds. This does not cover physical hardware tests. The robot project supplies its own vendordeps and builds the library's `src` with `include` on the header path. Linking only the core and mechanisms does not require CTRE or REV.

## Hardware and simulation wiring

This example uses a Talon FX pivot and a SPARK Flex roller. On Desktop, the same `MotorConfig` goes to a `MotorIOSim` with the matching motor model. Pass `true` to `Intake` for a Falcon 500 instead of a Kraken X60. Select the CAN bus and port that match your wiring.

```cpp
#include <memory>
#include <utility>

#include "chargerlib/core/MotorIOSim.hpp"
#include "chargerlib/mechanisms/ProfiledPivotMechanism.hpp"
#include "chargerlib/mechanisms/RollerMechanism.hpp"
#include "chargerlib/vendors/ctre/TalonFXMotorIO.hpp"
#include "chargerlib/vendors/rev/SparkMotorIO.hpp"
#include "wpi/framework/RobotBase.hpp"

namespace intake_example {
using namespace chargerlib;
using namespace wpi::units;
using namespace wpi::units::literals;
using wpi::math::DCMotor;

struct MotorBinding {
    std::unique_ptr<MotorIO> io;
    MotorIOSim* sim = nullptr;  // Aliases io when running on Desktop.

    static MotorBinding Sim(DCMotor model, MotorConfig config, BatterySimManager& battery) {
        auto io = std::make_unique<MotorIOSim>(model, 0.01_kg_sq_m, config, battery);
        auto* sim = io.get();
        return {std::move(io), sim};
    }
};

MotorBinding MakePivot(BatterySimManager& battery, bool falcon) {
    const MotorConfig config{.gearRatio = 20.0};  // Motor turns per output turn.
    if (wpi::RobotBase::IsReal()) {
        return {std::make_unique<chargerlib::ctre::TalonFXMotorIO>(
            10, ::ctre::phoenix6::CANBus{"canivore"}, config)};
    }
    return MotorBinding::Sim(falcon ? DCMotor::Falcon500() : DCMotor::KrakenX60(), config, battery);
}

MotorBinding MakeRoller(BatterySimManager& battery) {
    const auto model = DCMotor::NeoVortex();
    MotorConfig config{.gearRatio = 4.0};
    config.velocity.kV = model.Voltage({}, 4_tps) / 1_tps;
    if (wpi::RobotBase::IsReal()) {
        return {std::make_unique<chargerlib::rev::SparkFlexMotorIO>(wpi::CANPort::CAN_S0, 11, config)};
    }
    return MotorBinding::Sim(model, config, battery);
}

class Intake {
public:
    Intake(BatterySimManager& battery, bool falcon = false)
        : pivotMotor{MakePivot(battery, falcon)}, rollerMotor{MakeRoller(battery)} {
        if (wpi::RobotBase::IsReal()) beam = std::make_unique<DigitalSensorIODIO>(0, true);
        else beam = std::make_unique<DigitalSensorIOSim>();
        roller = std::make_unique<RollerMechanism>(
            *rollerMotor.io, RollerConfig{"/Subsystems/IntakeRoller", 0.1_tps}, beam.get());
    }

    void Deploy() { pivot.SetGoal(0.25_tr); }
    void Agitate(bool forward) {
        pivot.SetGoal(forward ? 0.21_tr : 0.17_tr, ProfileConstraints{0.15_tps, 0.6_tr_per_s_sq});
    }
    void Stow() { pivot.SetGoal(0_tr); }
    void IntakePiece() { roller->SetVoltage(6_V); }
    void HoldSpeed() { roller->SetVelocity(2_tps); }
    bool HasPiece() const { return roller->HasGamePiece(); }
    void Disable() { pivot.Stop(); roller->Stop(); }

    void SetSimBeam(bool occupied) {
        if (!wpi::RobotBase::IsReal()) {
            auto& simulated = static_cast<DigitalSensorIOSim&>(*beam);
            simulated.SetConnected(true);
            simulated.SetTriggered(occupied);
        }
    }
    void Periodic(second_t dt) { pivot.Periodic(dt); roller->Periodic(); }
    void StepSimulation(second_t dt) {
        if (pivotMotor.sim) pivotMotor.sim->Step(dt);
        if (rollerMotor.sim) rollerMotor.sim->Step(dt);
    }

private:
    MotorBinding pivotMotor, rollerMotor;
    std::unique_ptr<DigitalSensorIO> beam;
    ProfiledPivotMechanism pivot{*pivotMotor.io,
        {"/Subsystems/IntakePivot", 0_tr, 0.3_tr, {1_tps, 3_tr_per_s_sq}, 0.01_tr}};
    std::unique_ptr<RollerMechanism> roller;
};
}  // namespace intake_example
```

Own one `BatterySimManager` for the robot, constructed before its simulated motors. Call `Periodic(dt)` on all mechanisms, then on Desktop step all simulated motors, then call `battery.Update()` **once** for the entire robot. `MotorIOSim` already registers its live current; do not register it again. Pivot deploy, agitate, and stow all use the same adapter position gains (Slot 0). Only the reference trajectory changes. A roller can also accept a `DistanceSensorIO*` such as `ctre::CANrangeDistanceIO`: either connected sensor may report a piece.

For an elevator, use `ProfiledLinearMechanism` with, for example, `LinearConfig{"/Subsystems/Elevator", 0_m, 1_m, 0.05_m, {0.8_mps, 2_mps_sq}, 0.01_m}`. Here 0.05 m is the travel per **output** turn, so a 0.5 m goal commands a final reference of 10 output turns. Use a `LinearProfileConstraints` override for slower approaches. The adapter applies the gear ratio, not the mechanism.

## Vision wiring

Use one filter per camera and the local NT clock for capture timestamps. The following uses example field bounds; substitute the actual field dimensions and send accepted measurements to your pose estimator with the returned timestamp and uncertainties.

```cpp
#include <memory>

#include "chargerlib/core/VisionPoseFilter.hpp"
#include "wpi/driverstation/RobotState.hpp"
#include "wpi/framework/RobotBase.hpp"
#include "wpi/nt/ntcore_cpp.hpp"

namespace vision_example {
using namespace chargerlib;
using namespace wpi::units;
using namespace wpi::units::literals;

second_t Now() { return second_t{static_cast<double>(wpi::nt::Now()) * 1e-6}; }

class Camera {
public:
    Camera() {
        if (wpi::RobotBase::IsReal()) io = std::make_unique<LimelightVisionIO>("limelight-front");
        else io = std::make_unique<VisionIOSim>();
    }

    void SetSimEstimate(const wpi::math::Pose2d& pose, second_t captureTime) {
        if (!wpi::RobotBase::IsReal()) {
            auto& sim = static_cast<VisionIOSim&>(*io);
            sim.SetConnected(true);
            sim.SetTarget(true, 0_deg, 0_deg, 2.0);
            sim.SetMegaTag2({pose, captureTime, 2, 1.5_m, 2.0});
        }
    }

    VisionFilterResult Poll(turn_t yaw, turns_per_second_t yawRate) {
        io->SetRobotOrientation(yaw, yawRate);
        VisionInputs inputs;
        io->UpdateInputs(inputs);
        return filter.Evaluate(inputs, yawRate,
            wpi::RobotState::IsDisabled() ? VisionFilterMode::DisabledHeadingSeed
                                         : VisionFilterMode::EnabledTracking, Now());
    }

private:
    std::unique_ptr<VisionIO> io;
    VisionPoseFilter filter{{.minX = 0_m, .maxX = 16_m, .minY = 0_m, .maxY = 8_m}};
};
}  // namespace vision_example
```

Use `result.measurement` only when populated; otherwise `result.reason` explains why the frame was rejected.

## AdvantageScope, visualization, and safety

- Each mechanism logs `<root>/MotorInputs` and `<root>/State` to both NT and WPILOG. Plot goal, setpoint, and measured position from the profile state in AdvantageScope. An encoder-equipped pivot also logs `<root>/AbsoluteEncoderInputs` and `<root>/Calibrated`. Its `MotorInputs` still reports the raw motor frame. Pass an explicit DataLog and NT instance to the constructor to isolate tests.
- For visualization, include `wpi/smartdashboard/Mechanism2d.hpp`, `wpi/smartdashboard/MechanismLigament2d.hpp`, and `wpi/telemetry/Telemetry.hpp`. Create a `wpi::Mechanism2d`, obtain a root with `canvas.GetRoot("Pivot", 0.5, 0.5)`, and append a ligament with `root->Append<wpi::MechanismLigament2d>("Arm", 0.35, 0_deg)`. Pass the ligament to the pivot (angle) or linear mechanism (length, at 1 canvas unit per meter). After the mechanisms update, call `wpi::telemetry::Log("IntakeMechanism", canvas)` each loop. The Alpha 8 `RobotBase` setup registers the default NT telemetry backend and publishes this under `/Telemetry/IntakeMechanism`. Tests that run without a `RobotBase` must register their own backend to publish a canvas. No SmartDashboard or Sendable calls are needed.
- Borrowed IO, sensors, log sinks, and ligaments must outlive the mechanism. Commands take effect during `Periodic`; `Stop()` disables immediately. Keep calling periodic while disabled so commands are discarded and not replayed upon enable.
- If a pivot uses an absolute encoder, it stays disabled until the adjusted reading maps to exactly one legal position. It latches a software offset without resetting the motor encoder, then requires a fresh command. Do not use a one-turn sensor alone where multiple startup positions can produce the same reading.
- Profile velocity limits constrain the **reference**, not physical velocity. A moving reference can take time to decelerate after a slower constraint is selected. Software position limits guard output commands; inertia or external loads can still carry the mechanism past a bound. Use hardware protection where required.