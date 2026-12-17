# ChargerLib

Owned and maintained by **FRC Team 7174 (Charger Robotics)**.

ChargerLib is a C++23 library for FRC SystemCore and Desktop Sim. Choose your motor and sensors at the robot boundary; the same mechanism class runs on either backend.

## Architecture and scope

Public headers live under `include/chargerlib/`. The four directories below separate robot logic from hardware choices. `core`, `mechanisms` and **all** of `src/` depend on no vendor SDK. Mechanisms borrow core interfaces; only the robot composition code should select concrete adapters.

| Layer | Responsibility |
| --- | --- |
| `core` | WPILib-only IO contracts, simulation, battery load aggregation, struct logging, and vision |
| `vendors/ctre` | Header-only Phoenix 6 adapters (Talon FX/FXS, CANdi, CANcoder, CANrange, Pigeon) |
| `vendors/rev` | Header-only REVLib SPARK MAX and Flex adapters |
| `mechanisms` | WPILib-only roller control, angular/linear profiles, limits, telemetry, and visualization |

Verified with WPILib/GradleRIO **2027.0.0-alpha-8**, CTRE Phoenix 6 **26.70.0-alpha-2**, and REVLib **2027.0.0-alpha-9** in Desktop Debug and Release tests and SystemCore Debug and Release cross-builds. This does not cover physical hardware tests. The robot project supplies its own vendordeps and builds the library's `src` with `include` on the header path. Linking only the core and mechanisms does not require CTRE or REV.

Like an IO-based AdvantageKit project, you can separate snapshots from control, substitute simulations and inspect structured data in AdvantageScope. ChargerLib writes NT4 and `.wpilog` data; it intentionally does **not** provide deterministic `.wpilog` replay, replace the scheduler or reconstruct loop timing. A log plot is not a rerun of the controller.

## Install in a robot project

From the root of **2027-TEMPLATE**, run `git submodule update --init --recursive` and then `.\gradlew.bat build`. No root `build.gradle` edits are needed: the robot component already compiles `ChargerLib/src` and exports `ChargerLib/include`; the test suite also sees those headers. Do not add the same submodule twice.

For a new host without the submodule, run these commands at its root:

```powershell
git submodule add https://github.com/team7174/ChargerLib.git ChargerLib
git submodule update --init --recursive
```

Record `.gitmodules` and the `ChargerLib` gitlink together. A fresh clone needs `--recurse-submodules`. To keep the host Gradle file unchanged, start with the template's source layout and build configuration or use an existing build that already discovers those two directories. Git alone does not add compiler paths. In a stock project that only scans its own source roots, arrange equivalent source and include paths before building. There is no standalone wrapper here.

Install only the dependencies your **whole robot and tests** use. The mixed example below needs both SDKs even on desktop: a runtime branch cannot remove includes. Build metadata is optional; see [diagnostics](#build-tuning-and-device-health).

## Core IO and desktop simulation

`MotorIO::UpdateInputs` fills a `MotorInputs` snapshot. Read `connected` before using it. `SetPosition` and `SetVelocity` take output turns and turns per second; `SetVoltage` requests volts and `Disable` stops output. Keep the ratio in `MotorConfig`, not in each command. Choose physical gains, inertia and current limits for your system; the examples demonstrate wiring, not tuned gains.

| Core header | Real or abstract input | Desktop control |
| --- | --- | --- |
| `DigitalSensorIO.hpp` | `DigitalSensorIODIO` (channel, inversion) | `DigitalSensorIOSim::SetTriggered` |
| `DistanceSensorIO.hpp` | `DistanceSensorIO` | `DistanceSensorIOSim::SetDistance` and `SetDetectionThreshold` |
| `AbsoluteEncoderIO.hpp` | `DutyCycleAbsoluteEncoderIO` (also `DutyCycleEncoderIO`; channel, offset, inversion) | `AbsoluteEncoderIOSim::SetPosition` and `SetVelocity` |
| `GyroIO.hpp` | `GyroIO::ResetYaw` and `UpdateInputs` | `GyroIOSim.hpp`: set rate, then `Step(dt)` |

Use `SetConnected(false)` on a simulation to exercise disconnect handling. For a custom plant, retain the `BatterySimManager::Registration` returned by `Register` for the load's lifetime. Its callback must read **live supply current**, not a captured initial value. Destroy the registration before the callback's dependencies. Never write simulated battery voltage independently.

## Hardware and simulation wiring

Under `chargerlib/vendors/ctre/`, include `TalonFXMotorIO.hpp`, `CANcoderIO.hpp`, `CANrangeDistanceIO.hpp` or `PigeonGyroIO.hpp` for the corresponding `chargerlib::ctre` class. `chargerlib/vendors/rev/SparkMotorIO.hpp` provides both `chargerlib::rev::SparkMaxMotorIO` and `chargerlib::rev::SparkFlexMotorIO`. These adapters are header-only; do not add their implementation to `src/`.

This example uses a Talon FX pivot and a SPARK Flex roller. On Desktop, the same `MotorConfig` goes to a `MotorIOSim` with the matching motor model. Pass `true` to `Intake` for a Falcon 500 instead of a Kraken X60. Select the CAN bus and port that match your wiring.

```cpp
#include <memory>
#include <utility>

#include "chargerlib/core/MotorIOSim.hpp"
#include "chargerlib/core/BatterySimManager.hpp"
#include "chargerlib/core/DigitalSensorIO.hpp"
#include "chargerlib/core/MotorIO.hpp"
#include "chargerlib/mechanisms/ProfiledPivotMechanism.hpp"
#include "chargerlib/mechanisms/RollerMechanism.hpp"
#include "chargerlib/vendors/ctre/TalonFXMotorIO.hpp"
#include "chargerlib/vendors/rev/SparkMotorIO.hpp"
#include "wpi/framework/RobotBase.hpp"
#include "wpi/hardware/bus/CANPort.hpp"
#include "wpi/math/system/DCMotor.hpp"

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

Own one `BatterySimManager` before its simulated motors. Call `Periodic(dt)` on profiles and `Periodic()` on rollers, then step simulated motors and call `battery.Update()` **once** for the robot. `MotorIOSim` registers itself. The template also registers drive and steer supply current once; do not add either load again. Pivot trajectories share position Slot 0. A roller accepts a `DistanceSensorIO*` such as `chargerlib::ctre::CANrangeDistanceIO`; either connected sensor may report a piece.

TalonFX enforces supply and stator limits. SPARK Smart Current Limit is motor-side only (rounded down); supply draw is an estimate from duty and output current, **not** a supply cap. Simulation always applies both limits, uses 25 °C and ignores regenerative charging. Its position loop uses PID + kS and velocity uses PID + kS + kV. Plain setpoints carry no acceleration request. Verify polarity, limit behavior and gains on hardware.

For an elevator, use `ProfiledLinearMechanism` with, for example, `LinearConfig{"/Subsystems/Elevator", 0_m, 1_m, 0.05_m, {0.8_mps, 2_mps_sq}, 0.01_m}`. Here 0.05 m is the travel per **output** turn, so a 0.5 m goal commands a final reference of 10 output turns. Use a `LinearProfileConstraints` override for slower approaches. The adapter applies the gear ratio, not the mechanism.

### Motor groups and sensors

Pass a fourth constructor argument such as `std::vector<chargerlib::MotorFollower>{{12, false}, {13, true}}` to a Talon or SPARK adapter. IDs must be unique on the leader bus. Use the same controller type and motor model. `opposed` reverses that follower relative to the leader. `MotorInputs.currentDraw` sums supply amps (estimated on REV); position, velocity, applied voltage and temperature are the leader's. Ignore the entire snapshot if `connected` is false. Current limits apply per controller. For `TalonFXSMotorIO` also pass the actual fifth argument, e.g. `::ctre::phoenix6::signals::MotorArrangementValue::NEO_JST` for a NEO with JST feedback. No arrangement is assumed.

`CANcoderIO` natively supports both the CTRE CANcoder and the WCP ThroughBore Encoder Powered by CANcoder (SKU WCP-1655). `CANdiDigitalIO` borrows a Phoenix CANdi and reads `Channel::S1` or `Channel::S2` using the device's configured closed state, then optional inversion. Two channels can share one device. `SparkAbsoluteEncoderIO` borrows `spark.GetAbsoluteEncoder()`; retain its controller and use native Alpha 9 rotations and rotations/second, not RPM or custom conversion factors. DIO derives velocity from shortest turn deltas; sample faster than half a turn per cycle.

### Loaded plants and live tuning

`ArmMotorIOSim` and `ElevatorMotorIOSim` take `(model, physical, motorConfig, battery)`. For example use `ArmSimConfig{2_kg, 0.6_m, -0.1_tr, 0.25_tr, 0_tr}` (uniform rod unless `inertia` is supplied) or `ElevatorSimConfig{5_kg, 0.04_m, 0_m, 1.2_m, 0.2_m}` (drum radius; travel per turn is `2*pi*radius`). Gravity defaults on. Stops are physical, not controller soft limits. Poll `AtMinLimit()` and `AtMaxLimit()` after `Step(dt)`. Both plants use WPILib zero-voltage damping when disabled. All three motor sims self-register once.

For optional live gains initialize a `TunableNumber` with the tuning flag and the corresponding default. On `if (gain.HasChanged())` range-check `gain.Get()`, update the typed `config.position` or `config.velocity` field and call `motor.UpdateGains(config.position, config.velocity)`. Disabled tunables never fire; enabled ones fire once initially, then on changes. Controllers validate and skip unchanged pairs. Tuning does not persist to flash. A rejected setpoint or gain disables output. Reconfigure failed hardware before resuming.

### Turrets, pinion calibration and presets

`TurretMechanism` borrows a calibrated motor reporting continuous output turns. Configure both soft stops or neither. `SetPosition` selects an explicit turn count; `SetWrappedPosition` chooses the nearest legal equivalent heading, or the angularly closest stop if unreachable. `atGoal` refers to the resolved setpoint and requires low velocity. `SetVelocity` blocks outward travel at a stop. Software stops are sampled, not braking-distance guarantees. Call `Periodic()` even when disabled, `Stop()` on interruption, and reissue after feedback loss. Inspect `/MotorInputs` and `/State` below the configured root.

`EasyCRT{60, 13, 17, 2.0}` describes a 60-tooth gear turning twice per mechanism turn. Supply zero-corrected pinion angles signed in the direction of common travel. `Solve(a,b)` returns output turns modulo `Period()` (LCM of pinion teeth divided by common teeth and ratio). `Solve(a,b,low,high)` selects the cycle nearest the range midpoint and clamps. Require travel shorter than one period; invalid readings/ranges and half-step ties return `nullopt`. Combined tooth error must stay below half the pinion GCD. Check both sensors' health before calibration.

`MechanismPresets.hpp` provides `FlywheelPreset(config)` (coast) and `ClimberPreset(config)` (brake). Pass `.motor` to IO and `.Roller(root)` to a roller. Tune `.velocityTolerance` and `.jamCurrent`; `Jammed(inputs)` is instantaneous, so gate on commanded motion and debounce startup. Brake neutral is not an active load hold. On arm/elevator sims `HomeTriggered()` follows `AtMinLimit()`; `SetHomeTrigger(true/false)` injects a switch reading and `std::nullopt` restores automatic behavior without moving either hard stop.

## Profiles, limits and visualization

`Deploy` uses the configured constraints; `Agitate` overrides both speed and acceleration for that goal. `Stow` returns to the defaults. Both profiles clamp goals to their configured range. Check `AtGoal(tolerance)` rather than assuming that sending a goal means it was reached. Use `Stop()` on interruption. The roller accepts voltage or velocity; `HasGamePiece()` is feedback, not an automatic stop command.

With an encoder, measure its reported position at mechanical zero **after** sensor inversion and sensor offsets. Set `PivotConfig::absoluteZeroOffset` to that reading (the pivot subtracts it modulo one turn). Do not subtract it again in the adapter. Run `Periodic` to establish a unique in-range frame, then issue a new command only when calibrated and enabled. Test the startup and cross-check cases in [safety](#advantagescope-visualization-and-safety).

```cpp
#include "chargerlib/core/AbsoluteEncoderIO.hpp"
#include "chargerlib/core/MotorIO.hpp"
#include "chargerlib/mechanisms/ProfiledLinearMechanism.hpp"
#include "chargerlib/mechanisms/ProfiledPivotMechanism.hpp"
#include "wpi/smartdashboard/Mechanism2d.hpp"
#include "wpi/smartdashboard/MechanismLigament2d.hpp"
#include "wpi/telemetry/Telemetry.hpp"

namespace lift_example {
using namespace chargerlib;
using namespace wpi::units::literals;
struct Lift {
    wpi::Mechanism2d canvas{2, 2};
    ProfiledPivotMechanism pivot;
    ProfiledLinearMechanism elevator;

    Lift(MotorIO& arm, AbsoluteEncoderIO& encoder, MotorIO& lift)
        : pivot{arm, PivotConfig{"/Lift/Arm", 0_tr, 0.3_tr, {1_tps, 3_tr_per_s_sq},
                                 0.01_tr, 0.12_tr}, &encoder,
                canvas.GetRoot("Pivot", 0.5, 0.5)->Append<wpi::MechanismLigament2d>("Arm", 0.35, 0_deg)},
          elevator{lift, LinearConfig{"/Lift/Carriage", 0_m, 1_m, 0.05_m,
                                       {0.8_mps, 2_mps_sq}, 0.01_m},
                   canvas.GetRoot("Base", 1.5, 0.1)->Append<wpi::MechanismLigament2d>("Lift", 0.1, 90_deg)} {}

    void Approach() {
        if (!pivot.IsCalibrated()) return;
        pivot.SetGoal(0.2_tr);
        elevator.SetGoal(0.5_m, LinearProfileConstraints{0.2_mps, 1_mps_sq});
    }
    void Periodic(wpi::units::second_t dt) {
        pivot.Periodic(dt);
        elevator.Periodic(dt);
        wpi::telemetry::Log("IntakeMechanism", canvas);
    }
};
}  // namespace lift_example
```

The sample offset is illustrative. The startup check guards the pivot, not the elevator: establish the linear zero separately and implement any required collision interlocks in the robot.

## Vision wiring

`LimelightVisionIO` reads `botpose_wpiblue` (MT1) and `botpose_orb_wpiblue` (MT2). Keep the estimator in the same field frame. Capture time in seconds is the local NT sample timestamp in **nanoseconds** times `1e-9`, minus header element 6 in milliseconds times `1e-3`. Do not subtract latency twice. Before the first valid heartbeat, fresh pose or targeting samples can establish connectivity. Once a heartbeat has been seen, it must keep advancing. Disabled heading seeding uses MT1; enabled tracking prefers MT2.

Use one filter per camera and the local NT clock for capture timestamps. The following uses example field bounds; substitute the actual field dimensions and send accepted measurements to your pose estimator with the returned timestamp and uncertainties.

```cpp
#include <memory>

#include "chargerlib/core/VisionPoseFilter.hpp"
#include "chargerlib/core/VisionIO.hpp"
#include "wpi/driverstation/RobotState.hpp"
#include "wpi/framework/RobotBase.hpp"
#include "wpi/nt/ntcore_cpp.hpp"

namespace vision_example {
using namespace chargerlib;
using namespace wpi::units;
using namespace wpi::units::literals;

second_t Now() { return second_t{static_cast<double>(wpi::nt::Now()) * 1e-9}; }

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

Use `result.measurement` only when populated. Do not supply cached orientation from `GyroInputs` when `connected` is false. Enabled tracking rejects malformed MT2 and excessive yaw before fallback. Only absent/no-tag or stale MT2 may fall back to MT1. An absent topic or a double-array publisher awaiting its first sample counts as missing. A wrong topic type, published empty or short array, or nonfinite value anywhere in the 11-field header is malformed (zero tags and timestamp -1). Targeting requires fresh tv, tx, ty and ta, independently of pose selection.

### Camera simulation and driver input

`LimelightVisionIOSim` takes `std::vector<VisionTag>` (`id`, field `Pose3d`) and `CameraSimConfig`. Supply a **camera-to-robot** transform, full FOV angles, range, latency, XY and heading standard deviations and seed. Call `Update(capturePose, deliveryTime)` once per simulated frame. The sim timestamps both estimates at delivery minus latency; it does not buffer pose history. `Heartbeat()` advances on connected updates, independently of tag visibility. `SetConnected(false)` clears the frame. Targeting chooses the largest projected 165 mm square (+tx right, +ty up); areas are image percentages, without occlusion or tag-face modeling.

Configure `SwerveInputStream` with `Deadband(0.08).Exponent(2).Scale(4_mps, 6_rad_per_s).HeadingLock(4, 0, 0.1, 10_deg)`. `Evaluate(x, y, turn, pose, measured, dt)` consumes normalized sticks and measured **field-relative** `ChassisVelocities`, returning field-relative velocities. `AllianceFlip(true)` negates translation only. Manual turn releases lock; `AimAt(fieldPoint, flightTime)` takes priority, subtracting measured translation during flight. Clear with `AimAt(std::nullopt)`. `Collision()` compares measured translational jerk against `CollisionThreshold` (m/s³); this is a one-cycle heuristic. `Reset()` clears history on disable.

### System diagnostics, 3D and offline replay

System metadata includes `OSVersion` (Linux kernel release or platform fallback), `WPILibVersion` and `BuildVersion`. `Update({gyroInputs, radioStatus, framesPerSecond})` accepts optional host samples; Alpha 8 CAN status lacks frame counts. Missing samples yield disconnected `IMU`, `unavailable` network status and -1 FPS. `LoopAlertActive`, `LoopThresholdSeconds` and `LoopOverrunSeconds` show when and by how much a loop exceeded its budget. `LOG_STRUCT_INPUTS(logger, inputs)` forwards one snapshot to both sinks.

Call `Robot3DPoseLogger::ComputeChain(links, base)` separately for measured and desired `Transform3d` sequences. Each local transform follows the previous pose; the optional base defaults to identity and is excluded from the returned vector. Start a separate chain for each branch, then concatenate in component order before `Log`.

`TelemetryManager` records loop intervals and cumulative overruns under `/ChargerLib/System`, with a MEDIUM alert above `SetLoopThreshold` (25 ms default). CAN metrics use the supplied port or CAN_S0, warning on three consecutive increases of bus-off or TX-full counters. Host percentages, thermal zone 0 and NT clients refresh once per second. Unsupported measurements are -1. Disk space is for the working filesystem; below 10% raises an alert. `LogConsole(message)` writes timestamped `messages` and `/ChargerLib/Console` records between Start and Close.

`Robot3DPoseLogger::Log(measured, setpoints)` writes Pose3d spans to `/Subsystems/Robot3D/Measured` and `/Subsystems/Robot3D/Setpoint`. Use component order matching the AdvantageScope model; omitting setpoints clears ghosts. Keep sinks alive until the logger is destroyed.

Construct `LogReplayReader` with a filename or a byte span (copied). `reader.ForEach<chargerlib::MotorInputs>("/Lift/MotorInputs", callback)` invokes `callback(timestampNs, snapshot)` in file order and returns the count. The reader preserves WPILib timestamps (microsecond on-disk precision), matches exact struct names, follows entry lifetimes, skips unrelated types and rejects wrong-sized matching records. It does not reschedule commands or reconstruct unlogged state.

## Build, tuning and device health

Use one logger per stable absolute path (no trailing or doubled slash). `StructLogger<T>::Log` appends a record and publishes the same snapshot on NT. Construct after robot initialization. The following example owns its simulated gyro; in a subsystem, read the chosen `GyroIO` instead. The template already starts a manager, so reuse it rather than starting another.

```cpp
#include <optional>
#include "chargerlib/core/BuildInfo.hpp"
#include "chargerlib/core/ConnectionAlertMonitor.hpp"
#include "chargerlib/core/GyroIOSim.hpp"
#include "chargerlib/core/StructLogger.hpp"
#include "chargerlib/core/TelemetryManager.hpp"
#include "chargerlib/core/TunableNumber.hpp"

namespace health_example {
using namespace chargerlib;
struct Diagnostics {
    TelemetryManager telemetry;
    GyroIOSim gyro;
    StructLogger<GyroInputs> samples{"/Sensors/Gyro"};
    ConnectionAlertMonitor warnings;
    TunableNumber gain;

    explicit Diagnostics(bool tuning) : gain{"Intake/Gain", 0.2, tuning} {
        telemetry.Start(std::nullopt);
    }
    double Periodic(wpi::units::second_t dt) {
        gyro.Step(dt);
        GyroInputs inputs{};
        gyro.UpdateInputs(inputs);
        samples.Log(inputs);
        warnings.Update("Gyro", inputs.connected);
        telemetry.Update();
        return gain.Get();
    }
    void Shutdown() { telemetry.Close(); }
};
}  // namespace health_example
```

`Start(std::nullopt)` skips power distribution, not battery voltage. `Update()` samples `/ChargerLib/Match/TimeSeconds`, `/ChargerLib/Robot/Disabled` and `/ChargerLib/Power/BatteryVolts`. With a working port, `/ChargerLib/Power/ChannelAmps` receives complete, finite, nonnegative samples. `Close()` does not close separate struct loggers; destroy those before their sinks too.

MSVC reports Debug or Release. SystemCore GCC exposes identical preprocessor flags for `-Og -g` and `-O2`, so both report `Optimized` unless you supply a `CHARGERLIB_BUILD_CONFIG` string literal. This avoids mislabeling a debug binary as release.

The template uses `2027_alpha7` as the installer directory containing Alpha 8 Maven artifacts. The default team is **7174**. Adopting teams can run `.\gradlew.bat build -PteamNumber=<TEAM_NUMBER>` after replacing `<TEAM_NUMBER>` with their own number. Repeat the override when deploying. Test paths live outside deploy. The template sets `deleteOldFiles = true`, so a static-file deployment removes obsolete files from the target deploy directory, including old test autos.

Keep `TelemetryManager` scoped to the robot and destroy it before its sinks. `Close()` releases sampled entries and NT publishers without stopping the shared log. Call it before an earlier sink shutdown. It is safe to repeat or restart after closing.

Default metadata needs no Gradle edits, generated files or Git executable. Include `chargerlib/core/BuildInfo.hpp` for `chargerlib::BuildInfo::Current()`. `TelemetryManager::Start` publishes Commit, Ref, Dirty, Timestamp, Configuration and Target once under `/ChargerLib/Build/` on NT and WPILOG. The timestamp is `__DATE__` and `__TIME__` when `src/TelemetryManager.cpp` was compiled, not deployment time. Configuration and platform are inferred from compiler macros. Commit, ref and dirty status default to `unknown`; optionally supply string-literal definitions `CHARGERLIB_GIT_SHA`, `CHARGERLIB_GIT_BRANCH`, `CHARGERLIB_GIT_DIRTY` when compiling that translation unit. Defining them only in robot code will not work. Automatic NT logging may provide an additional NT-prefixed copy.

Include `chargerlib/core/TunableNumber.hpp` and keep a `chargerlib::TunableNumber gain{"Intake/Gain", 0.2, tuningEnabled}` alive after RobotBase initialization. The flag defaults to false: no publisher, just the finite default. When enabled the WPILib tunables backend drives `gain.Get()`; nonfinite values fall back to the default. Read it in the control loop and apply range checks and units. It does not automatically reconfigure hardware gains stored at construction.

Include `chargerlib/core/ConnectionAlertMonitor.hpp`, keep a `chargerlib::ConnectionAlertMonitor warnings;` and call `warnings.Update("Intake motor", inputs.connected)` after each read. Use distinct, stable device names; a reconnect clears only that warning. Alpha 8 calls its yellow warning severity `wpi::util::Alert::Level::MEDIUM`.

Gyro V2 appends a connection byte; old logs retain their original schema. Phoenix signals must have good status, finite values and valid timestamps no older than 100 ms (1 s for device temperature). SPARK requires all six channels to advance after baseline and within 100 ms. Invalid motor requests clear output before throwing. A TalonFX control error attempts neutral and invalidates the next snapshot so mechanisms discard the request.

## AdvantageScope, visualization, and safety

- Each mechanism logs `<root>/MotorInputs` and `<root>/State` to both NT and WPILOG. Plot goal, setpoint, and measured position from the profile state in AdvantageScope. An encoder-equipped pivot also logs `<root>/AbsoluteEncoderInputs` and `<root>/Calibrated`. Its `MotorInputs` still reports the raw motor frame. Pass an explicit DataLog and NT instance to the constructor to isolate tests.
- For visualization, include `wpi/smartdashboard/Mechanism2d.hpp`, `wpi/smartdashboard/MechanismLigament2d.hpp`, and `wpi/telemetry/Telemetry.hpp`. Create a `wpi::Mechanism2d`, obtain a root with `canvas.GetRoot("Pivot", 0.5, 0.5)`, and append a ligament with `root->Append<wpi::MechanismLigament2d>("Arm", 0.35, 0_deg)`. Pass the ligament to the pivot (angle) or linear mechanism (length, at 1 canvas unit per meter). After the mechanisms update, call `wpi::telemetry::Log("IntakeMechanism", canvas)` each loop. The Alpha 8 `RobotBase` setup registers the default NT telemetry backend and publishes this under `/Telemetry/IntakeMechanism`. Tests that run without a `RobotBase` must register their own backend to publish a canvas. No SmartDashboard or Sendable calls are needed.
- Borrowed IO, sensors, log sinks, and ligaments must outlive the mechanism. Commands take effect during `Periodic`; `Stop()` disables immediately. Keep calling periodic while disabled so commands are discarded and not replayed upon enable.
- An encoder-equipped pivot needs a unique absolute solution and a fresh command after startup or calibration loss. A relative jump beyond `continuityTolerance` (default 0.025 turns) plus twice the larger adjacent speed times dt invalidates calibration. Connected absolute feedback must resolve uniquely within limits and agree with the relative frame within `absoluteTolerance` (default 0.005 turns) plus one sample of travel. An absolute end stop overrides an interior relative reading even within that allowance. Absolute-only loss retains a continuous relative frame but removes that independent check. Do not use a one-turn sensor alone where multiple startup positions can produce the same reading.
- Profile velocity limits constrain the **reference**, not physical velocity. A moving reference can take time to decelerate after a slower constraint is selected. Software position limits guard output commands; inertia or external loads can still carry the mechanism past a bound. Use hardware protection where required.

## Maintaining ChargerLib

1. **New sensor:** follow `include/chargerlib/core/DistanceSensorIO.hpp` and `src/DistanceSensorIO.cpp`. Define a typed snapshot with `connected`, a virtual destructor and a const `UpdateInputs` that fills the snapshot. Specify units, sign, freshness and disconnected behavior. Supply a controllable sim. Test initial state, invalid inputs, disconnect and recovery.
2. **New vendor:** implement that interface entirely under `include/chargerlib/vendors/` in a vendor namespace. Keep SDK includes, device configuration, unit conversion, status checks and neutral-on-error handling there. Use inline definitions. Add the matching vendordep and adapter tests in the host, never in core. Verify a translation unit consuming only core and mechanisms without vendor include paths.
3. **New mechanism:** put the public header in `include/chargerlib/mechanisms/` and implementation in `src/`. Borrow IO; keep config and state typed. Validate limits and timing, define what clears requests, log inputs and state, and exercise disabled, fault, boundary and recovery cases. Register any additional simulated load exactly once.
4. **Removal:** first remove robot bindings, callbacks, dependent commands and tests for the retired feature. Unused adapter headers need not be deleted. To retire one upstream, remove its header and only unshared helpers; drop the host dependency only after searching all robot and test includes. For a mechanism remove the header **and** compiled source, then prune unreferenced types and serializers. Keep shared helpers and old log readers. Rebuild all consumers.

### Struct compatibility

Treat `wpi::util::Struct<T>` as a wire format. Keep `GetTypeName`, `GetSchema`, `GetSize`, `Pack` and `Unpack` consistent in field order, widths, units and byte offsets. Register nested schemas where needed. Never serialize native padding. Test known bytes as well as round trips. For incompatible changes (including appending a field), give the changed type a new wire name, e.g. `ChargerLibGyroInputsV2` for the connection byte. Version affected enclosing schemas too. Preserve old schema definitions in historical logs and support their names in downstream readers; a new serializer does not migrate existing `.wpilog` files.

### Upgrade and release checks

The host's normal suite does not scan this submodule. From the host root also run `./gradlew.bat build -I ChargerLib/tests/include-tests.gradle --console=plain` to include the library Catch2 cases in both desktop variants without changing the robot build.

Use a clean host checkout with the intended library revision. Align GradleRIO, installed WPILib artifacts, C++ toolchains and the host's Phoenix 6 and REVLib manifests. Compare the resolved headers and release notes, not a previous season's examples. Recheck units, NT timestamp scale, struct layout, signal freshness, current limits and controller slots. Keep SDK changes inside the adapters.

From the **2027-TEMPLATE root** on Windows:

```powershell
.\gradlew.bat build
.\gradlew.bat linkWpilibUserProgramLinuxsystemcoreDebugExecutable linkWpilibUserProgramLinuxsystemcoreReleaseExecutable
```

Inspect both desktop Catch2 runs (Debug and Release), not just the linker output. The Gradle task names contain `GoogleTestExe`, but `src/test/cpp/main.cpp` runs Catch2. Recompile each example as a separate C++23 translation unit with the robot's include paths and warnings as errors. Check Desktop Sim, recorded schemas and device behavior on the bench before publishing a new library revision. Cross-linking is not a hardware test.

## License

ChargerLib is distributed under the [MIT License](LICENSE). WPILib and vendor SDKs retain their own licenses.