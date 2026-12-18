#include <array>
#include <fstream>
#include "chargerlib/core/BatteryHealthMonitor.hpp"
#include "chargerlib/core/DutyCycleAbsoluteEncoderIO.hpp"
#include "chargerlib/core/LogHealthMonitor.hpp"
#include "chargerlib/core/SystemCoreGyroIO.hpp"
#include "chargerlib/core/MotorIOSim.hpp"
#include "wpi/simulation/DutyCycleEncoderSim.hpp"
#include <limits>
#include <map>
#include <memory>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include "chargerlib/core/ArmMotorIOSim.hpp"
#include "chargerlib/core/EasyCRT.hpp"
#include "chargerlib/core/ElevatorMotorIOSim.hpp"
#include "chargerlib/core/LoggedAutoChooser.hpp"
#include "chargerlib/core/UnitMetadata.hpp"
#include "chargerlib/mechanisms/ProfiledLinearMechanism.hpp"
#include "chargerlib/mechanisms/ProfiledPivotMechanism.hpp"
#include "chargerlib/mechanisms/RollerMechanism.hpp"
#include "chargerlib/swerve/SwerveDiagnostics.hpp"
#include "chargerlib/core/Robot3DPoseLogger.hpp"
#include "chargerlib/core/TelemetryManager.hpp"
#include "chargerlib/mechanisms/MechanismPresets.hpp"
#include "chargerlib/mechanisms/TurretMechanism.hpp"
#include "wpi/datalog/DataLogReader.hpp"
#include "wpi/datalog/DataLogWriter.hpp"
#include "wpi/util/MemoryBuffer.hpp"
#include "wpi/simulation/DriverStationSim.hpp"
#include "wpi/simulation/SimHooks.hpp"
#include "wpi/tunables/MockTunableBackend.hpp"
#include "wpi/tunables/TunableRegistry.hpp"
#include "wpi/tunables/Tunables.hpp"
#include "wpi/util/raw_ostream.hpp"

using namespace chargerlib;
using namespace wpi::units;
using namespace wpi::units::literals;

namespace {
struct Logs {
    wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::Create();
    std::string bytes;
    wpi::log::DataLogWriter writer{std::make_unique<wpi::util::raw_string_ostream>(bytes)};
    ~Logs() { wpi::nt::NetworkTableInstance::Destroy(nt); }
};
using DS = wpi::sim::DriverStationSim;
struct Enabled {
    bool attached = DS::GetDsAttached(), enabled = DS::GetEnabled();
    static void Set(bool on) { DS::SetEnabled(on); DS::NotifyNewData(); }
    Enabled() { DS::SetDsAttached(true); Set(true); }
    ~Enabled() { DS::SetDsAttached(attached); Set(enabled); }
};
struct Motor : MotorIO {
    MotorConfig settings;
    MotorConfig GetMotorConfig() const override { return settings; }
    MotorInputs sample{.connected = true};
    std::optional<turn_t> position;
    std::optional<turns_per_second_t> velocity;
    void UpdateInputs(MotorInputs& out) const override { out = sample; }
    void Disable() override { position.reset(); velocity.reset(); }
    void SetVoltage(volt_t) override { FAIL("Unexpected voltage"); }
    void SetPosition(turn_t goal) override { Disable(); position = goal; }
    void SetVelocity(turns_per_second_t goal) override { Disable(); velocity = goal; }
};
const turn_t invalid{std::numeric_limits<double>::quiet_NaN()};
}  // namespace

TEST_CASE("Unit metadata reaches direct log and live diagnostics") {
    Logs logs;
    TelemetryManager manager;
    manager.Start(std::nullopt, logs.writer, logs.nt);
    SwerveDiagnosticsLogger diagnostics{logs.writer, logs.nt};
    diagnostics.Log(SkidResult{2, true});
    diagnostics.Log(CollisionResult{});
    logs.writer.Flush();
    const std::span raw{reinterpret_cast<const uint8_t*>(logs.bytes.data()), logs.bytes.size()};
    wpi::log::DataLogReader reader{wpi::util::MemoryBuffer::GetMemBufferCopy(raw)};
    std::map<std::string_view, std::string_view> metadata;
    for (const auto& record : reader) {
        wpi::log::StartRecordData start;
        if (record.GetStartData(&start)) metadata[start.name] = start.metadata;
    }
    auto check = [&](std::string_view path, std::string_view unit) {
        const std::string json = "{\"unit\":\"" + std::string{unit} + "\"}";
        CHECK(UnitMetadata::Json(unit) == json);
        CHECK((logs.nt.GetDoubleTopic(path).GetProperty("unit") == wpi::util::json{unit}));
        CHECK(metadata.at(path) == json);
    };
    check("/ChargerLib/System/LoopTimeSeconds", "seconds");
    check("/ChargerLib/System/IMU/YawRateTurnsPerSecond", "turns/s");
    check("/ChargerLib/Power/BatteryVolts", "volts");
    check("/ChargerLib/Power/EstimatedInternalResistanceOhms", "ohms");
    check("/ChargerLib/Power/RestingVolts", "volts");
    check("/ChargerLib/Power/MinVoltage", "volts");
    check("/ChargerLib/System/Radio/RSSI", "dBm");
    for (int i = 0; i < 5; ++i) {
        auto root = "/ChargerLib/System/CAN/can_s" + std::to_string(i);
        check(root + "/Utilization", "ratio");
        check(root + "/MaxBandwidth", "bits/s");
        check(root + "/FramesPerSecond", "Hz");
    }
    check("/ChargerLib/Swerve/Jerk", "m/s^3");
    check("/ChargerLib/Swerve/Ax", "m/s^2");
    check("/ChargerLib/Swerve/SkidRatio", "ratio");
}

TEST_CASE("SystemCore IMU desktop fallback and per-port overrides") {
    Logs logs;
    TelemetryManager manager;
    manager.Start(std::nullopt, logs.writer, logs.nt);
    TelemetryManager::SystemInputs inputs;
    for (auto mount : {wpi::OnboardIMU::LANDSCAPE, wpi::OnboardIMU::PORTRAIT}) {
        SystemCoreGyroIO gyro{mount};
        gyro.ResetYaw(1_tr);
        gyro.Feed(inputs);
        REQUIRE(inputs.imu);
        CHECK_FALSE(inputs.imu->connected);
        CHECK(inputs.imu->yaw == 0_tr);
    }
    auto load = logs.nt.GetDoubleTopic("/ChargerLib/System/CAN/can_s4/Utilization").Subscribe(-2);
    auto fd = logs.nt.GetBooleanTopic("/ChargerLib/System/CAN/can_s4/CanFD").Subscribe(false);
    inputs.canBuses[4] = CanBusSample{true, true, 0.35, 8000000, 1200, 1, 2, 3, 4};
    manager.Update(inputs);
    CHECK(load.Get() == 0.35);
    CHECK(fd.Get());
    inputs.canBuses[4]->utilization = invalid.value();
    manager.Update(inputs);
    CHECK(load.Get() == -1);
    CHECK_FALSE(fd.Get());
}

TEST_CASE("VH-109 nested network, bad link, parse failure and recovery") {
    const std::string good = R"({"mode":"STA","networkStatus6":{"ssid":"7174","isLinked":true,"channel":5,"signalDbm":-51,"signalNoiseRatio":23,"txRateMbps":12,"rxRateMbps":8}})";
    std::optional<std::string> body = good;
    RadioStatusPoller radio{"", [&] { return body; }};
    radio.PollOnce();
    auto s = radio.Latest();
    REQUIRE(s.linked);
    CHECK(s.ssid == "7174"); CHECK(s.mode == "STA"); CHECK(s.channel == 5);
    CHECK(s.rssi == -51); CHECK(s.snr == 23); CHECK(s.txMbps == 12); CHECK(s.rxMbps == 8);
    body = R"({"isLinked":true,"rssi":-90})";
    radio.PollOnce();
    CHECK(radio.Latest().badLink);
    body = "{";
    radio.PollOnce();
    CHECK_FALSE(radio.Latest().available);
    CHECK_FALSE(radio.AlertActive());
    body.reset();
    radio.PollOnce();
    CHECK(radio.AlertActive());
    body = good;
    radio.PollOnce();
    CHECK_FALSE(radio.AlertActive());
    Logs logs;
    TelemetryManager manager;
    manager.Start(std::nullopt, logs.writer, logs.nt);
    auto network = logs.nt.GetStringTopic("/ChargerLib/System/Network/Status").Subscribe("");
    manager.Update({.radio = radio.Latest()});
    CHECK(network.Get() == "connected");
}

TEST_CASE("Battery load steps, invalid gaps, sag and recovery") {
    BatteryHealthMonitor monitor;
    monitor.Update(12_V, 0_A);
    auto h = monitor.Update(11_V, 50_A);
    CHECK(h.estimatedInternalResistanceOhms == Catch::Approx(0.02));
    CHECK(h.restingVolts == Catch::Approx(12));
    CHECK_FALSE(monitor.AlertActive());
    monitor.Update(volt_t{invalid.value()}, 50_A);
    CHECK(monitor.Update(8_V, 20_A).estimatedInternalResistanceOhms == Catch::Approx(0.02));
    CHECK(monitor.AlertActive());
    CHECK(monitor.Update(12_V, 21_A).minVoltage == 8);
    CHECK_FALSE(monitor.AlertActive());
}

TEST_CASE("High resistance alone activates the battery alert") {
    BatteryHealthMonitor weak;
    weak.Update(12_V, 0_A);
    CHECK(weak.Update(10_V, 50_A).weakBattery);
    CHECK(weak.AlertActive());
}

TEST_CASE("DIO raw zero, reverse, wrap and reconnect") {
    DutyCycleAbsoluteEncoderIO encoder{1, 0.25_tr, true};
    wpi::sim::DutyCycleEncoderSim pin{1};
    AbsoluteEncoderInputs input;
    pin.SetConnected(false);
    encoder.UpdateInputs(input);
    CHECK_FALSE(input.connected);
    pin.SetConnected(true);
    pin.Set(0.30);
    encoder.UpdateInputs(input);
    CHECK(input.connected);
    CHECK(input.absolutePosition.value() == Catch::Approx(0.95));
    CHECK(input.velocity == 0_tps);
}

TEST_CASE("Shared simulation voltage and feedback ramps stop immediately") {
    MotorConfig cfg;
    cfg.openLoopRampPeriod = -1_s;
    CHECK_THROWS(cfg.Validate());
    cfg.openLoopRampPeriod = 1_s;
    cfg.closedLoopRampPeriod = second_t{invalid.value()};
    CHECK_THROWS(cfg.Validate());
    cfg.closedLoopRampPeriod = 2_s;
    cfg.position.kP = 10_V / 1_tr;
    BatterySimManager battery;
    MotorIOSim motor{wpi::math::DCMotor::KrakenX60(), kilogram_square_meter_t{0.1}, cfg, battery};
    MotorInputs sample;
    motor.SetVoltage(10_V);
    motor.Step(20_ms);
    motor.UpdateInputs(sample);
    CHECK(sample.appliedVoltage.value() == Catch::Approx(0.24));
    motor.Disable();
    motor.UpdateInputs(sample);
    CHECK(sample.appliedVoltage == 0_V);
    motor.SetPosition(1_tr);
    motor.Step(20_ms);
    motor.UpdateInputs(sample);
    CHECK(sample.appliedVoltage.value() == Catch::Approx(0.12));
}

TEST_CASE("USB pre-sync files, clock changes, writer stall, low space and recovery") {
    namespace fs = std::filesystem;
    using M = LogHealthMonitor;
    const auto t = M::Clock::now();
    const auto dir = fs::temp_directory_path() / ("charger-" + std::to_string(t.time_since_epoch().count()));
    REQUIRE(fs::create_directory(dir));
    fs::path file = "WPILIB_1970-test.wpilog";
    std::ofstream{dir / file} << "test";
    M monitor{dir, std::numeric_limits<std::uintmax_t>::max()};
    CHECK(monitor.Update(file, true, {}, {}, t) == file);
    CHECK_FALSE(monitor.WallClockValid());
    auto synced = std::chrono::sys_days{std::chrono::year{2026}/1/1};
    file = monitor.Update(file, true, {}, synced, t);
    CHECK(monitor.WallClockValid());
    CHECK(file.string().starts_with("20260101"));
    CHECK(fs::file_size(dir / file) == 4);
    monitor.Update(file, false, {}, synced, t + std::chrono::seconds{6});
    CHECK(monitor.Stalled());
    std::ofstream{dir / file, std::ios::app} << "x";
    monitor.Update(file, false, {}, synced, t + std::chrono::seconds{7});
    CHECK_FALSE(monitor.Stalled());
    CHECK(monitor.LowSpace());
    fs::remove(dir / file);
    fs::remove(dir);
    monitor.Update(file);
    CHECK(monitor.Missing());
}

TEST_CASE("Auto chooser logs the effective name and ordered choices only on changes") {
    Logs logs;
    const std::vector<std::string> names{"No motion", "Leave"};
    auto selected = logs.nt.GetStringTopic("/ChargerLib/Auto/Selected").Subscribe("");
    auto options = logs.nt.GetStringArrayTopic("/ChargerLib/Auto/Options").Subscribe({});
    LoggedAutoChooser chooser{names, logs.writer, logs.nt};
    CHECK(selected.Get() == names.front());
    CHECK(options.Get() == names);
    logs.writer.Flush();
    const auto initial = logs.bytes.size();
    chooser.SetDefault("Leave");
    CHECK(selected.Get() == names.back());
    logs.writer.Flush();
    CHECK(logs.bytes.find("Leave", initial) != std::string::npos);
    CHECK(logs.bytes.find("No motion", initial) != std::string::npos);
    const auto changed = logs.bytes.size();
    chooser.SetDefault("Leave");
    logs.writer.Flush();
    CHECK(logs.bytes.size() == changed);
    CHECK_THROWS(chooser.SetDefault("Unknown"));

    using namespace wpi::tunables;
    auto backend = std::make_shared<MockTunableBackend>();
    const auto prefix = GetTable().GetPath() + "TestAuto/";
    TunableRegistry::RegisterBackend(prefix, backend);
    Publish("TestAuto", chooser.Tunable());
    TunableRegistry::Update();
    backend->SetString(prefix + "selected", "No motion");
    TunableRegistry::Update();
    CHECK(chooser.GetSelected() == names.front());
    CHECK(selected.Get() == names.front());
    logs.writer.Flush();
    CHECK(logs.bytes.find("No motion", changed) != std::string::npos);
    CHECK(logs.bytes.find("Leave", changed) != std::string::npos);
}

TEST_CASE("Skid detection removes rotation and rejects low speeds") {
    using wpi::math::Translation2d;
    SwerveSkidDetector detector{{Translation2d{0_m, 0.5_m}, Translation2d{0_m, -0.5_m},
                                 Translation2d{0_m, 0.25_m}, Translation2d{0_m, -0.25_m}}};
    std::array<wpi::math::SwerveModuleVelocity, 4> wheels{};
    wheels[0].velocity = meters_per_second_t{0.05};
    CHECK(detector.Update(wheels, {}).skidRatio == 1);
    wheels[0].velocity = 1_mps;
    wheels[1].velocity = 3_mps;
    wheels[2].velocity = 1.5_mps;
    wheels[3].velocity = 2.5_mps;
    const radians_per_second_t omega{2};
    CHECK_FALSE(detector.Update(wheels, omega).isSkidding);
    wheels[1].velocity = 5_mps;
    CHECK(detector.Update(wheels, omega).skidRatio == 2);
    CHECK(detector.Update(wheels, omega).isSkidding);
}

TEST_CASE("Jerk uses both axes, holds briefly and resets after invalid samples") {
    CollisionDetector detector{HorizontalJerk{40}, 100_ms};
    using Accel = meters_per_second_squared_t;
    CHECK_FALSE(detector.Update({}, {}, 100_ms).collisionDetected);
    const auto impact = detector.Update(Accel{3}, Accel{4}, 100_ms);
    CHECK(impact.jerk.value() == Catch::Approx(50));
    CHECK(impact.collisionDetected);
    CHECK(detector.Update(Accel{3}, Accel{4}, 50_ms).collisionDetected);
    CHECK_FALSE(detector.Update(Accel{3}, Accel{4}, 50_ms).collisionDetected);
    for (double dt : {0., -1., invalid.value()}) {
        CHECK_FALSE(detector.Update({}, {}, second_t{dt}).collisionDetected);
        CHECK(detector.Update(Accel{10}, {}, 20_ms).jerk.value() == 0);
    }
}

TEST_CASE("Motor protection drops requests across trips, disconnects and disable") {
    Enabled ds;
    Logs logs;
    Motor motor;
    motor.settings.thermalCutoff = celsius_t{0};
    CHECK_THROWS(motor.settings.Validate());
    motor.settings.thermalCutoff = celsius_t{80};
    motor.settings.thermalResumeMargin = celsius_t{invalid.value()};
    CHECK_THROWS(motor.settings.Validate());
    motor.settings.thermalResumeMargin = celsius_t{5};
    auto exercise = [&](auto& mechanism, auto request, auto tick) {
        request();
        tick();
        REQUIRE((motor.velocity || motor.position));
        motor.sample.temperature = celsius_t{80};
        tick();
        CHECK(mechanism.IsThermalTripped());
        CHECK_FALSE((motor.velocity || motor.position));
        motor.sample.temperature = celsius_t{75};
        request();
        tick();
        CHECK(mechanism.IsThermalTripped());
        motor.sample.temperature = celsius_t{74};
        tick();
        CHECK(mechanism.IsThermalTripped());
        motor.sample.connected = false;
        request();
        tick();
        motor.sample.connected = true;
        Enabled::Set(false);
        request();
        tick();
        Enabled::Set(true);
        tick();
        CHECK(mechanism.IsThermalTripped());
        CHECK_FALSE((motor.velocity || motor.position));
        request();
        tick();
        CHECK_FALSE(mechanism.IsThermalTripped());
        CHECK((motor.velocity || motor.position));
    };
    SECTION("roller") {
        RollerMechanism roller{motor, {"/RollerThermal"}, logs.writer, logs.nt};
        exercise(roller, [&] { roller.SetVelocity(1_tps); }, [&] { roller.Periodic(); });
    }
    SECTION("turret") {
        TurretMechanism turret{motor, {"/TurretThermal"}, logs.writer, logs.nt};
        exercise(turret, [&] { turret.SetVelocity(1_tps); }, [&] { turret.Periodic(); });
    }
    SECTION("pivot") {
        PivotConfig config{"/PivotThermal", 0_tr, 1_tr, {1_tps, turns_per_second_squared_t{1}}};
        ProfiledPivotMechanism pivot{motor, config, logs.writer, logs.nt};
        exercise(pivot, [&] { pivot.SetGoal(1_tr); }, [&] { pivot.Periodic(20_ms); });
    }
    SECTION("linear") {
        LinearConfig config{"/LinearThermal", 0_m, 1_m, 1_m, {1_mps, meters_per_second_squared_t{1}}};
        ProfiledLinearMechanism lift{motor, config, logs.writer, logs.nt};
        exercise(lift, [&] { lift.SetGoal(1_m); }, [&] { lift.Periodic(20_ms); });
    }
}

TEST_CASE("Exponential references seed, retarget, clamp and differ from trapezoids") {
    Enabled ds;
    Logs logs;
    Motor motor;
    auto exercise = [&]<class Mechanism>(auto config, auto unit) {
        auto& model = config.exponentialProfile.emplace();
        CHECK_THROWS(config.Validate());
        model.maxVoltage = 6_V;
        model.kV = decltype(model.kV){2};
        model.kA = decltype(model.kA){1};
        Mechanism axis{motor, config, logs.writer, logs.nt};
        axis.SetGoal(unit * 2.0);
        axis.Periodic(20_ms);
        CHECK(axis.GetState().setpointPosition.value() == 0);
        axis.Periodic(20_ms);
        const auto speed = axis.GetState().setpointVelocity.value();
        CHECK(speed == Catch::Approx(3 * (1 - std::exp(-0.04))));
        CHECK(axis.GetState().goalPosition == unit);
        axis.SetGoal(unit * 0.5);
        axis.Periodic(20_ms);
        CHECK(axis.GetState().setpointVelocity.value() > speed);
        for (int i = 0; i < 100; ++i) axis.Periodic(20_ms);
        CHECK(axis.GetState().setpointPosition == unit * 0.5);
        axis.Stop();
        motor.sample.position = 0.2_tr;
        axis.SetGoal(unit, config.constraints);
        axis.Periodic(20_ms);
        CHECK(axis.GetState().setpointPosition.value() == Catch::Approx(0.2));
        axis.Periodic(20_ms);
        CHECK(axis.GetState().setpointVelocity.value() == Catch::Approx(0.02));
    };
    exercise.operator()<ProfiledPivotMechanism>(PivotConfig{"/ArmExp", 0_tr, 1_tr,
        {1_tps, turns_per_second_squared_t{1}}}, 1_tr);
    motor.sample.position = {};
    exercise.operator()<ProfiledLinearMechanism>(LinearConfig{"/LiftExp", 0_m, 1_m, 1_m,
        {1_mps, meters_per_second_squared_t{1}}}, 1_m);
}

TEST_CASE("EasyCRT reconstructs fractional travel across pinion wraps and clamps after reduction") {
    EasyCRT crt{60, 12, 20, 2};
    CHECK(crt.Period() == 0.5_tr);
    for (int i = 0; i < 500; ++i) {
        const double turns = i * 0.001;
        const auto result = crt.Solve(turn_t{std::fmod(turns * 10, 1.)}, turn_t{std::fmod(turns * 6, 1.)});
        REQUIRE(result);
        CHECK(result->value() == Catch::Approx(turns).margin(1e-10));
    }
    CHECK(crt.Solve(0_tr, 0.4_tr, -0.08_tr, 0.2_tr) == -0.08_tr);
    CHECK(crt.Solve(0_tr, 0.6_tr, -0.2_tr, 0.08_tr) == 0.08_tr);
    CHECK_FALSE(crt.Solve(invalid, 0_tr));
    CHECK_FALSE(crt.Solve(0_tr, 0_tr, 0_tr, 0.5_tr));
    CHECK_FALSE(crt.Solve(0_tr, 0.1_tr));
    CHECK_THROWS((EasyCRT{60, 0, 17}));
    CHECK_THROWS((EasyCRT{60, 13, 17, 0}));
    EasyCRT coprime{100, 13, 17};
    CHECK(coprime.Solve(turn_t{100. / 13}, turn_t{100. / 17})->value() == Catch::Approx(1));
}

TEST_CASE("Turret respects wraps, limits, feedback loss and command lifetime") {
    Enabled ds;
    Logs logs;
    Motor motor;
    TurretMechanism turret{motor, {"/TestTurret", -0.6_tr, 0.6_tr}, logs.writer, logs.nt};
    auto stream = logs.nt.GetStructTopic<TurretState>("/TestTurret/State").Subscribe({});
    motor.sample.position = 0.49_tr;
    turret.SetWrappedPosition(-0.49_tr);
    turret.Periodic();
    REQUIRE(motor.position);
    CHECK(motor.position->value() == Catch::Approx(0.51));
    motor.sample.position = *motor.position;
    turret.Periodic();
    CHECK(stream.Get().atGoal);
    turret.SetWrappedPosition(-0.25_tr);
    turret.Periodic();
    CHECK(motor.position == -0.25_tr);
    turret.SetPosition(2_tr);
    turret.Periodic();
    CHECK(motor.position == 0.6_tr);
    motor.sample.position = 0.6_tr;
    turret.SetVelocity(1_tps);
    turret.Periodic();
    CHECK_FALSE(motor.velocity);
    CHECK(stream.Get().mode == TurretMode::Limited);
    turret.SetVelocity(-1_tps);
    motor.sample.velocity = -1_tps;
    turret.Periodic();
    CHECK(motor.velocity == -1_tps);
    CHECK(stream.Get().atGoal);
    motor.sample.connected = false;
    turret.Periodic();
    CHECK(stream.Get().mode == TurretMode::Fault);
    motor.sample.connected = true;
    turret.Periodic();
    CHECK_FALSE(motor.velocity);
    turret.SetPosition(0_tr);
    turret.Periodic();
    CHECK_THROWS(turret.SetPosition(invalid));
    CHECK_FALSE(motor.position);
    Enabled::Set(false);
    turret.SetPosition(0_tr);
    Enabled::Set(true);
    turret.Periodic();
    CHECK_FALSE(motor.position);
    TurretMechanism freeMotor{motor, {"/Continuous"}, logs.writer, logs.nt};
    motor.sample.position = 3.9_tr;
    freeMotor.SetWrappedPosition(0.125_tr);
    freeMotor.Periodic();
    CHECK(motor.position == 4.125_tr);
    freeMotor.Stop();
    CHECK_FALSE(motor.position);
}

TEST_CASE("Turret state wire offsets and preset thresholds") {
    using Codec = wpi::util::Struct<TurretState>;
    std::array<std::uint8_t, 26> bytes{};
    Codec::Pack(bytes, {1_tr, 2_tr, -1_tps, TurretMode::Velocity, true});
    CHECK(bytes[7] == 0x3f);
    CHECK(bytes[15] == 0x40);
    CHECK(bytes[23] == 0xbf);
    CHECK(bytes[24] == 3);
    CHECK(bytes[25] == 1);
    CHECK(Codec::Unpack(bytes).velocity == -1_tps);
    CHECK_FALSE(FlywheelPreset().motor.brakeMode);
    auto climb = ClimberPreset();
    CHECK(climb.motor.brakeMode);
    MotorInputs stalled{.currentDraw = 40_A, .connected = true};
    CHECK(climb.Jammed(stalled));
    stalled.velocity = 1_tps;
    CHECK_FALSE(climb.Jammed(stalled));
    stalled.connected = false;
    CHECK_FALSE(climb.AtVelocity(stalled, 1_tps));
}

TEST_CASE("Home overrides never alter simulated hard stops") {
    BatterySimManager battery;
    auto model = wpi::math::DCMotor::KrakenX60();
    ArmMotorIOSim arm{model, {1_kg, 0.4_m, 0_tr, 0.2_tr, 0_tr}, {}, battery};
    ElevatorMotorIOSim lift{model, {4_kg, 0.04_m, 0_m, 1_m, 1_m}, {}, battery};
    auto check = [](auto& plant, bool atBottom) {
        CHECK(plant.AtMinLimit() == atBottom);
        CHECK(plant.AtMaxLimit() == !atBottom);
        plant.SetHomeTrigger(!atBottom);
        CHECK(plant.HomeTriggered() == !atBottom);
        CHECK(plant.AtMinLimit() == atBottom);
        plant.SetHomeTrigger(std::nullopt);
        CHECK(plant.HomeTriggered() == atBottom);
    };
    check(arm, true);
    check(lift, false);
}

TEST_CASE("System metrics follow provided samples, overruns and restart") {
    struct Clock {
        Clock() { wpi::sim::PauseTiming(); }
        ~Clock() { wpi::sim::ResumeTiming(); }
    } clock;
    Logs logs;
    auto nt = logs.nt;
    auto fps = nt.GetDoubleTopic("/ChargerLib/System/CAN/FramesPerSecond").Subscribe(-2);
    auto connected = nt.GetBooleanTopic("/ChargerLib/System/IMU/Connected").Subscribe(false);
    auto yaw = nt.GetDoubleTopic("/ChargerLib/System/IMU/YawTurns").Subscribe(-1);
    auto network = nt.GetStringTopic("/ChargerLib/System/Network/Status").Subscribe("");
    auto active = nt.GetBooleanTopic("/ChargerLib/System/LoopAlertActive").Subscribe(false);
    auto excess = nt.GetDoubleTopic("/ChargerLib/System/LoopOverrunSeconds").Subscribe(-1);
    TelemetryManager manager;
    manager.Start(std::nullopt, logs.writer, nt);
    manager.Update({GyroInputs{.yaw = 0.25_tr, .connected = true}, "up", 350.});
    CHECK(connected.Get());
    CHECK(yaw.Get() == 0.25);
    CHECK(network.Get() == "up");
    CHECK(fps.Get() == 350);
    for (auto key : {"OSVersion", "WPILibVersion", "BuildVersion"})
        CHECK_FALSE(nt.GetStringTopic(std::string{"/ChargerLib/System/"} + key).Subscribe("").Get().empty());
    wpi::sim::StepTiming(30_ms);
    manager.Update();
    CHECK(active.Get());
    CHECK(excess.Get() == Catch::Approx(0.005).margin(1e-6));
    CHECK_FALSE(connected.Get());
    CHECK(network.Get() == "unavailable");
    CHECK(fps.Get() == -1);
    manager.Close();
    manager.Start(std::nullopt, logs.writer, nt);
    manager.Update();
    CHECK_FALSE(active.Get());
    CHECK(excess.Get() == 0);
}

TEST_CASE("Robot3D resolves translated and rotated parents in both pose streams") {
    using namespace wpi::math;
    Logs logs;
    Robot3DPoseLogger logger{logs.writer, logs.nt};
    auto actual = logs.nt.GetStructArrayTopic<Pose3d>("/Subsystems/Robot3D/Measured").Subscribe({});
    auto desired = logs.nt.GetStructArrayTopic<Pose3d>("/Subsystems/Robot3D/Setpoint").Subscribe({});
    std::array links{Transform3d{0_m, 0_m, 1_m, Rotation3d{0_rad, 0_rad, 90_deg}},
                     Transform3d{2_m, 0_m, 0_m, Rotation3d{}}};
    auto measured = logger.ComputeChain(links);
    auto goal = logger.ComputeChain(links, Pose3d{1_m, 0_m, 1_m, Rotation3d{}});
    logger.Log(measured, goal);
    const auto poses = actual.Get(), targets = desired.Get();
    REQUIRE(poses.size() == 2);
    REQUIRE(targets.size() == 2);
    CHECK(poses[0].Z() == 1_m);
    CHECK(poses[1].Y().value() == Catch::Approx(2));
    CHECK(targets[1].X().value() == Catch::Approx(1));
    CHECK(targets[1].Z() == 2_m);
    CHECK(logger.ComputeChain({}).empty());
}