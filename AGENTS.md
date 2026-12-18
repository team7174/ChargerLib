# ChargerLib — FRC Team 7174 (Charger Robotics)

Attribute team work only to Team 7174. Paths are relative to this library.
See `README.md` for wiring examples, device behavior and release checks.

## Architecture and zero-vendor boundary

- Keep reusable C++23 code in `chargerlib`. The host robot owns commands,
  hardware selection, bindings and dependency manifests.
- `include/chargerlib/{core,mechanisms,swerve}/` and all of
  `src/` depend only on standard C++ and WPILib. Never include CTRE, REV
  or other vendor headers, even transitively through an adapter.
- Keep adapters header-only with inline definitions. Under
  `include/chargerlib/vendors/ctre/` use `chargerlib::ctre` and qualify SDK
  symbols with `::ctre::`. Under `include/chargerlib/vendors/rev/` use
  `chargerlib::rev` and `::rev::`. Only consumers that include an adapter
  should need its SDK. Keep device configuration and status checks there.
- Mechanisms borrow core IO. Owners must outlive all users of IO, sensors,
  visualization ligaments, callbacks and log sinks.
- Follow `include/chargerlib/core/DistanceSensorIO.hpp` for new sensors:
  typed snapshot, `connected`, virtual destructor, const `UpdateInputs`
  and controllable simulation. Define signs, units and freshness limits.
- Use `wpi::units` for public quantities: `turn_t`, `turns_per_second_t`,
  `volt_t`, `ampere_t`, `meter_t`. Keep gearing in `MotorConfig` and
  express motor position and velocity at the output, not the rotor.

## Telemetry and wire compatibility

- Pair `UnitMetadata::Json` with `UnitMetadata::Publish` for numeric diagnostics.
  Do not rescale existing signals. Keep thermal status separate from wire snapshots.
- Keep autonomous names in `LoggedAutoChooser` and command factories in the host.
  Preserve a safe first option and log both options and selection on every change.

- Every new IO and mechanism must expose typed snapshots through `StructLogger`
  and health compatible with `ConnectionAlertMonitor`. Feed the monitor each
  device's stable name and `connected` state every cycle, including recovery.
- Log the same snapshot to DataLog and NetworkTables with one logger per
  stable absolute key. Include motor inputs, goals, setpoints, outputs and
  mechanism state where applicable. Keep units explicit.
- Treat every `wpi::util::Struct<T>` as a wire contract. Never change an
  existing layout, field order, widths, offsets or units in place. Even an
  appended field requires a new versioned type and wire name (`V2`, `V3`).
- Version enclosing schemas too. Register nested schemas and preserve old
  readers so historical `.wpilog` recordings remain decodable for playback.
  Log playback is not deterministic re-execution of robot code.
- Keep `GetTypeName`, `GetSchema`, `GetSize`, `Pack` and `Unpack` consistent.
  Never serialize native padding. Test known bytes as well as round trips.

## Safety and WPILib 2027

- Motor adapters expose validated settings via `GetMotorConfig()`. Run `ThermalGuard`
  even while disabled. Never reuse a pre-trip request or recover from stale samples.
- Share reference seeding, clamping and invalidation across both profile modes.
  Use output turns or meters for Alpha 8 exponential gains, not rotor units.
- Use `SwerveModuleVelocity` in robot coordinates; reset jerk history after gaps.
- Keep both MotorPair inputs fresh before commanding either shaft. Preserve paired stops,
  thermal hysteresis, independent axis limits and common voltage scaling. Never double-count gearing.
- Keep arm elbow angles relative and verify the X/Z pose chain against Cartesian FK.
- Use field-frame shot velocities, bounded lead iterations and acceleration only until release.
  Keep LQR plant units consistent; derive delay compensation from nominal gains, not prior updates.
- Project signed wheel deltas, not accumulated distances. Reseed each module and estimator together.

- Reject nonfinite (`NaN` or `Inf`) setpoints and voltages. Disable or stop
  output before reporting an error; never leave the previous request active.
- Validate limits, elapsed time and feedback. Reject stale or invalid signals.
  Stop on interruption, keep periodic updates running while disabled and
  require a fresh command after faults or calibration loss.
- Check actual Alpha 8 C++ headers, not past seasons. Use `wpi::util::Alert::Level`
  (`MEDIUM` for warnings). Convert local NT nanoseconds to seconds with `1e-9`;
  subtract vision latency only once.
- Select real adapters with `wpi::RobotBase::IsReal()` in host composition.
  Use the same mechanisms, configuration and units with simulated IO.
- Register simulated motors with the injected `BatterySimManager` exactly once.
  `MotorIOSim` self-registers. For other loads, retain `BatterySimManager::Registration`
  and read live supply amps. Destroy the registration before its dependencies.
- Step each plant once before the host's single battery update. Never create
  a private manager or write simulated battery voltage directly.
- Arm and elevator sims share `SimMotorController`, including current limits,
  gain validation and one battery registration. Use output turns for both.
- Followers are one motor group. Validate unique CAN IDs, aggregate supply
  amps and fail health on any stale member. Require explicit FXS commutation.
- Gate tuning with `HasChanged()` and never persist live gain changes to flash.
- Use field-relative velocities for driver assist. Reset history on disable.
  Camera sim receives capture pose and delivery time; never reapply latency.
- Close every diagnostics entry, including on restart. Replay by exact topic,
  type and size using reader nanoseconds. Never infer a native C++ layout.

## SystemCore diagnostics

- Keep radio HTTP on its worker and filesystem probes off the scheduler. Inject
  bounded offline fetches and temp paths in tests. Never rename an active
  DataLogManager file behind its writer or guess the current file by timestamp.
- Pass fresh IMU, radio, total amps and CAN overrides through `SystemInputs`.
  Preserve aggregate CAN signals. Never infer FD, bandwidth or current from IDs.
- Reset battery history on pack changes. Keep ramp periods nonnegative, in
  seconds, and shared by both vendor families and all simulated plants.
  Disable immediately; current and voltage bounds take priority over ramping.

## Verification gate

- Test normal operation, boundaries, invalid inputs, disconnects, disable and
  recovery in the host. Check core and mechanisms compile without vendor paths.
- From the **2027-TEMPLATE host root**, run `.\gradlew.bat build` after each
  logical component. Also pass `-I ChargerLib/tests/include-tests.gradle` to run library tests.
- Require zero warnings, passing Desktop Debug and Release Catch2 tests and
  successful SystemCore Debug and Release cross-compiles and links. Distinguish
  cached results from fresh runs. Cross-compilation is not a hardware test.