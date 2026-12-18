#include <limits>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include "chargerlib/core/Robot3DPoseLogger.hpp"
#include "chargerlib/mechanisms/DifferentialMechanism.hpp"
#include "chargerlib/mechanisms/DoubleJointedArm.hpp"
#include "wpi/datalog/DataLogWriter.hpp"
#include "wpi/nt/DoubleTopic.hpp"
#include "wpi/simulation/DriverStationSim.hpp"
#include "wpi/util/raw_ostream.hpp"
#include "wpi/util/json.hpp"

using namespace chargerlib;
using namespace wpi::units;
using namespace wpi::units::literals;
using Catch::Approx;
namespace {
using DS = wpi::sim::DriverStationSim;
struct Shaft : MotorIO {
    MotorInputs inputs{.connected = true};
    std::optional<volt_t> command;
    MotorConfig GetMotorConfig() const override {
        MotorConfig config;
        config.thermalCutoff = celsius_t{80};
        return config;
    }
    void UpdateInputs(MotorInputs& out) const override { out = inputs; }
    void SetVoltage(volt_t value) override { command = value; }
    void Disable() override { command.reset(); }
    void SetVelocity(turns_per_second_t) override { FAIL("Unexpected velocity"); }
    void SetPosition(turn_t) override { FAIL("Unexpected position"); }
};
struct Rig {
    bool enabled = DS::GetEnabled(), attached = DS::GetDsAttached();
    wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::Create();
    std::string bytes;
    wpi::log::DataLogWriter log{std::make_unique<wpi::util::raw_string_ostream>(bytes)};
    Shaft a, b;
    void Enable(bool on) { DS::SetEnabled(on); DS::NotifyNewData(); }
    Rig() { DS::SetDsAttached(true); Enable(true); }
    ~Rig() { DS::SetDsAttached(attached); Enable(enabled); wpi::nt::NetworkTableInstance::Destroy(nt); }
    void CheckStops(auto& mechanism) {
        auto stopped = [&] {
            mechanism.Periodic();
            CHECK_FALSE(a.command);
            CHECK_FALSE(b.command);
            CHECK_FALSE(mechanism.AtGoal());
        };
        auto start = [&] {
            REQUIRE(mechanism.SetGoal({turn_t{.1}, turn_t{.05}}));
            mechanism.Periodic();
            REQUIRE(a.command);
            REQUIRE(b.command);
        };
        start();
        a.inputs.connected = false;
        stopped();
        a.inputs.connected = true;
        stopped();
        start();
        b.inputs.temperature = celsius_t{80};
        stopped();
        b.inputs.temperature = celsius_t{75};
        mechanism.SetGoal({});
        stopped();
        b.inputs.temperature = celsius_t{74};
        stopped();
        start();
        Enable(false);
        stopped();
        CHECK_FALSE(mechanism.SetGoal({}));
        Enable(true);
        stopped();
        start();
        CHECK_FALSE(mechanism.SetGoal({turn_t{std::numeric_limits<double>::quiet_NaN()}, {}}));
        stopped();
    }
};
}  // namespace

TEST_CASE("Arm solves both branches, respects limits and stops the pair") {
    Rig rig;
    DoubleJointedArmConfig config{1_m, .75_m};
    config.elbow.maximum = turn_t{.3};
    DoubleJointedArm arm{rig.a, rig.b, config, rig.log, rig.nt};
    const auto target = arm.ForwardKinematics(turn_t{.1}, turn_t{.2});
    for (bool up : {true, false}) {
        auto joints = arm.InverseKinematics(target, up);
        REQUIRE(joints);
        CHECK((joints->elbow.value() < 0) == up);
        CHECK(arm.ForwardKinematics(joints->shoulder, joints->elbow) == target);
        auto poses = Robot3DPoseLogger::ComputeChain(arm.Chain(*joints));
        CHECK(poses.back().X().value() == Approx(target.X().value()));
        CHECK(poses.back().Z().value() == Approx(target.Y().value()));
    }
    CHECK_FALSE(arm.InverseKinematics(wpi::math::Translation2d{2_m, 0_m}, true));
    CHECK_FALSE(arm.InverseKinematics({}, false));
    CHECK_FALSE(arm.InverseKinematics(arm.ForwardKinematics({}, turn_t{.4}), false));
    CHECK_FALSE(arm.SetGoal({{}, turn_t{.4}}));
    REQUIRE(arm.SetTarget(target, false));
    rig.a.inputs.position = turn_t{.1};
    rig.b.inputs.position = turn_t{.2};
    arm.Periodic();
    CHECK(arm.AtGoal());
    rig.CheckStops(arm);
}

TEST_CASE("Differential signs, ratio, limits, metadata and paired shutdown") {
    Rig rig;
    DifferentialConfig config;
    config.leftRatio = 2;
    config.rightRatio = -1;
    config.tilt.maximum = turn_t{.2};
    config.twist.minimum = turn_t{-.1};
    config.maxVoltage = 1_V;
    config.telemetryRoot = "/TestWrist";
    DifferentialMechanism wrist{rig.a, rig.b, config, rig.log, rig.nt};
    auto shafts = wrist.InverseKinematics({turn_t{.2}, turn_t{-.1}});
    CHECK(shafts.left.value() == Approx(.2));
    CHECK(shafts.right.value() == Approx(-.3));
    auto axes = wrist.ForwardKinematics(shafts);
    CHECK(axes.tilt.value() == Approx(.2));
    CHECK(axes.twist.value() == Approx(-.1));
    REQUIRE(wrist.SetGoal({turn_t{1}, turn_t{-1}}));
    wrist.Periodic();
    REQUIRE(rig.a.command);
    REQUIRE(rig.b.command);
    CHECK(rig.a.command->value() == Approx(2. / 3));
    CHECK(rig.b.command->value() == Approx(-1));
    CHECK((rig.nt.GetDoubleTopic("/TestWrist/Left/Command").GetProperty("unit") == wpi::util::json{"V"}));
    rig.a.inputs.position = shafts.left;
    rig.b.inputs.position = shafts.right;
    wrist.Periodic();
    CHECK(wrist.AtGoal());
    rig.CheckStops(wrist);
}