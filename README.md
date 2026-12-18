# ChargerLib

**FRC Team 7174 (Charger Robotics)** maintains this C++23 library for SystemCore and Desktop Sim.
Choose hardware or simulation in the robot project and run the same mechanism code on both.

[Browse the C++ API reference](https://team7174.github.io/ChargerLib/)

## Where code belongs

- **Zero vendors:** `src/`, `core/`, `swerve/` and `mechanisms/` use only standard C++ and WPILib.
- **Header-only adapters:** `vendors/ctre/` and `vendors/rev/` isolate SDK dependencies.
  Include adapters only where the host constructs hardware, not in shared mechanism headers.
- **Robot project:** owns IO, commands, bindings and vendordeps. Compile `src/` and add
  `include/` to the header search path. The Team 7174 template already does both.

## API quick reference

Paths below start at `include/chargerlib/`. For example, use `#include "chargerlib/core/MotorIO.hpp"`.

| Category | Header | Use it to |
| --- | --- | --- |
| **Core & Telemetry** | [`core/TelemetryManager.hpp`](include/chargerlib/core/TelemetryManager.hpp) | Track loop timing, power, CAN and system health. |
| | [`core/UnitMetadata.hpp`](include/chargerlib/core/UnitMetadata.hpp) | Pair `Json(unit)` on WPILOG entries with `Publish(topic, unit)` on NT4. |
| | [`core/LoggedAutoChooser.hpp`](include/chargerlib/core/LoggedAutoChooser.hpp) | Log autonomous names and selection changes; first name is the default. |
| | [`core/BuildInfo.hpp`](include/chargerlib/core/BuildInfo.hpp) | Identify the build and target in a log. |
| | [`core/StructLogger.hpp`](include/chargerlib/core/StructLogger.hpp) | Send one typed snapshot to DataLog and NetworkTables. |
| | [`core/ConnectionAlertMonitor.hpp`](include/chargerlib/core/ConnectionAlertMonitor.hpp) | Raise and clear alerts by device name. |
| | [`core/TunableNumber.hpp`](include/chargerlib/core/TunableNumber.hpp) | Detect live tuning changes when enabled. |
| | [`core/Robot3DPoseLogger.hpp`](include/chargerlib/core/Robot3DPoseLogger.hpp) | Publish measured and desired component poses. |
| | [`core/LogReplayReader.hpp`](include/chargerlib/core/LogReplayReader.hpp) | Read typed records in file order without rerunning commands. |
| **Motor & Sensor IO** | [`core/MotorIO.hpp`](include/chargerlib/core/MotorIO.hpp) | Configure gearing, limits, gains and motor groups. |
| | [`core/DigitalSensorIO.hpp`](include/chargerlib/core/DigitalSensorIO.hpp) | Read switches and beam breaks. |
| | [`core/DistanceSensorIO.hpp`](include/chargerlib/core/DistanceSensorIO.hpp) | Read range in meters and target detection. |
| | [`core/AbsoluteEncoderIO.hpp`](include/chargerlib/core/AbsoluteEncoderIO.hpp) | Measure absolute turns and angular speed. |
| | [`core/EasyCRT.hpp`](include/chargerlib/core/EasyCRT.hpp) | Resolve multi-turn position from two pinions. |
| | [`core/GyroIO.hpp`](include/chargerlib/core/GyroIO.hpp) | Read yaw, yaw rate and tilt. |
| | [`vendors/ctre/TalonFXMotorIO.hpp`](include/chargerlib/vendors/ctre/TalonFXMotorIO.hpp) | Drive Talon FX motors and followers. |
| | [`vendors/ctre/TalonFXSMotorIO.hpp`](include/chargerlib/vendors/ctre/TalonFXSMotorIO.hpp) | Drive Talon FXS with explicit commutation. |
| | [`vendors/ctre/CANcoderIO.hpp`](include/chargerlib/vendors/ctre/CANcoderIO.hpp) | Read a CANcoder absolute angle. |
| | [`vendors/ctre/CANdiDigitalIO.hpp`](include/chargerlib/vendors/ctre/CANdiDigitalIO.hpp) | Read either input on a shared CANdi. |
| | [`vendors/ctre/CANrangeDistanceIO.hpp`](include/chargerlib/vendors/ctre/CANrangeDistanceIO.hpp) | Configure proximity detection. |
| | [`vendors/ctre/PigeonGyroIO.hpp`](include/chargerlib/vendors/ctre/PigeonGyroIO.hpp) | Read Pigeon orientation. |
| | [`vendors/rev/SparkMotorIO.hpp`](include/chargerlib/vendors/rev/SparkMotorIO.hpp) | Drive SPARK MAX or Flex groups. |
| | [`vendors/rev/SparkAbsoluteEncoderIO.hpp`](include/chargerlib/vendors/rev/SparkAbsoluteEncoderIO.hpp) | Read a SPARK absolute encoder. |
| **Physics Sim** | [`core/BatterySimManager.hpp`](include/chargerlib/core/BatterySimManager.hpp) | Combine supply currents into one battery update. |
| | [`core/MotorIOSim.hpp`](include/chargerlib/core/MotorIOSim.hpp) | Model a geared motor and reflected load. |
| | [`core/ArmMotorIOSim.hpp`](include/chargerlib/core/ArmMotorIOSim.hpp) | Simulate a pivot with gravity and hard stops. |
| | [`core/ElevatorMotorIOSim.hpp`](include/chargerlib/core/ElevatorMotorIOSim.hpp) | Simulate carriage travel and a home switch. |
| | [`core/GyroIOSim.hpp`](include/chargerlib/core/GyroIOSim.hpp) | Integrate yaw rate over a simulation step. |
| **Mechanisms** | [`mechanisms/MechanismTypes.hpp`](include/chargerlib/mechanisms/MechanismTypes.hpp) | Define limits, motion constraints and logged state. |
| | [`mechanisms/MechanismPresets.hpp`](include/chargerlib/mechanisms/MechanismPresets.hpp) | Start with flywheel or climber settings. |
| | [`mechanisms/RollerMechanism.hpp`](include/chargerlib/mechanisms/RollerMechanism.hpp) | Control roller speed or voltage and sense pieces. |
| | [`mechanisms/ProfiledPivotMechanism.hpp`](include/chargerlib/mechanisms/ProfiledPivotMechanism.hpp) | Profile angular travel with optional absolute calibration. |
| | [`mechanisms/ProfiledLinearMechanism.hpp`](include/chargerlib/mechanisms/ProfiledLinearMechanism.hpp) | Profile linear travel in meters. |
| | [`mechanisms/TurretMechanism.hpp`](include/chargerlib/mechanisms/TurretMechanism.hpp) | Resolve wrapped headings within travel limits. |
| **Vision & Swerve** | [`core/VisionIO.hpp`](include/chargerlib/core/VisionIO.hpp) | Read Limelight frames or inject test estimates. |
| | [`core/VisionPoseFilter.hpp`](include/chargerlib/core/VisionPoseFilter.hpp) | Gate each camera's estimates before fusion. |
| | [`core/LimelightVisionIOSim.hpp`](include/chargerlib/core/LimelightVisionIOSim.hpp) | Generate delayed frames from field tags. |
| | [`core/SwerveInputStream.hpp`](include/chargerlib/core/SwerveInputStream.hpp) | Shape field-relative drive inputs and heading assist. |
| | [`swerve/SwerveDiagnostics.hpp`](include/chargerlib/swerve/SwerveDiagnostics.hpp) | Detect wheel slip and horizontal impacts. Pass each result to `SwerveDiagnosticsLogger::Log`. |

## Integration checks

- Keep borrowed IO, sensors and log sinks alive longer than their mechanisms.
- Use output turns and turns per second. Set motor turns per output turn in `MotorConfig` once.
- Set `thermalCutoff` on motor IO to protect the reported motor temperature. Custom IO must override
  `GetMotorConfig()`. After a trip, cool strictly below cutoff minus margin (default 5 °C) and reissue.
- Set `exponentialProfile` on pivot or linear configs with positive `maxVoltage`, `kV`, `kA` in
  volts per output velocity/acceleration (turns or meters). Explicit `SetGoal` limits select a trapezoid.
- Publish `LoggedAutoChooser::Tunable()` from the host. Map `GetSelected()` to a command factory;
  put a no-motion option first. Keep the chooser alive while published.
- Use matching robot-frame module order and radians/s. Reset collision history on disable.
- Check `connected` before using feedback. Call `Periodic` even while disabled and `Stop` on interruption.
- Step each simulated plant once, then update the shared battery once per loop.
- Use one pose filter per camera. Capture timestamps already account for latency.

## Build and test

From the **2027-TEMPLATE host root** in PowerShell:

```powershell
.\gradlew.bat build --rerun-tasks --no-build-cache --console=plain
.\gradlew.bat build -I ChargerLib/tests/include-tests.gradle --console=plain
```

The second command adds ChargerLib's Catch2 cases to the host suite. Check Desktop Debug and
Release tests and both SystemCore links. Cross-compilation does not verify hardware behavior.

For a local API preview, create `build/` if needed, then run `doxygen Doxyfile` from the library root and open
`build/docs/html/index.html`. The Pages workflow runs on pushes to `main` or by manual dispatch.

[MIT License](https://github.com/team7174/ChargerLib/blob/main/LICENSE)
