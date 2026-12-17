#include <array>
#include <limits>
#include <memory>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include "chargerlib/core/ArmMotorIOSim.hpp"
#include "chargerlib/core/EasyCRT.hpp"
#include "chargerlib/core/ElevatorMotorIOSim.hpp"
#include "chargerlib/core/Robot3DPoseLogger.hpp"
#include "chargerlib/core/TelemetryManager.hpp"
#include "chargerlib/mechanisms/MechanismPresets.hpp"
#include "chargerlib/mechanisms/TurretMechanism.hpp"
#include "wpi/datalog/DataLogWriter.hpp"
#include "wpi/simulation/DriverStationSim.hpp"
#include "wpi/simulation/SimHooks.hpp"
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