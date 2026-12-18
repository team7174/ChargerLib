#include <cmath>
#include <limits>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include "chargerlib/core/LqrController.hpp"
#include "chargerlib/core/ShootOnTheMove.hpp"
#include "chargerlib/swerve/TiltScaledOdometry.hpp"

using namespace chargerlib;
using namespace wpi::units;
using namespace wpi::units::literals;
using Catch::Approx;
namespace { constexpr double bad = std::numeric_limits<double>::quiet_NaN(); }

TEST_CASE("Field lead converges from predicted release or fails closed") {
    const wpi::math::Translation2d target{10_m, 0_m};
    const auto flight = [](meter_t d) { return second_t{d.value() / 10}; };
    const auto stationary = ShootOnTheMove::Solve({}, {}, {}, target, flight);
    REQUIRE(stationary.converged);
    CHECK(stationary.virtualTarget == target);
    CHECK(stationary.flightTime == 1_s);
    const auto lateral = ShootOnTheMove::Solve({}, {}, meters_per_second_t{2}, target, flight);
    REQUIRE(lateral.converged);
    CHECK(lateral.virtualTarget.Y().value() == Approx(-2 / std::sqrt(.96)).margin(1e-5));
    CHECK(lateral.aimHeading.Sin() == Approx(-.2).margin(1e-6));
    const auto closing = ShootOnTheMove::Solve({}, meters_per_second_t{1}, {}, target, flight);
    REQUIRE(closing.converged);
    CHECK(closing.effectiveDistance.value() == Approx(100. / 11).margin(1e-5));
    const auto delayed = ShootOnTheMove::Solve({}, {}, {}, target, [](meter_t) { return 1_s; },
                                                meters_per_second_squared_t{2}, {}, 1_s);
    REQUIRE(delayed.converged);
    CHECK(delayed.effectiveDistance == 7_m);
    CHECK_FALSE(ShootOnTheMove::Solve({}, meters_per_second_t{bad}, {}, target, flight).converged);
    CHECK_FALSE(ShootOnTheMove::Solve({}, {}, {}, target, [](meter_t) { return -1_s; }).converged);
    CHECK_FALSE(ShootOnTheMove::Solve({}, {}, {}, target, [](meter_t) { return second_t{bad}; }).converged);
    int calls = 0;
    CHECK_FALSE(ShootOnTheMove::Solve({}, meters_per_second_t{1}, {}, target,
        [&](meter_t) { return ++calls % 2 ? 1_s : 2_s; }).converged);
    CHECK(calls == 10);
}

TEST_CASE("LQR closes simulated velocity and position loops with saturation") {
    auto speed = LqrController::Velocity(2, .5, .25, 2, 20_ms, 6_V);
    auto position = LqrController::Position(2, .5, .1, .25, 2, 20_ms, 6_V);
    CHECK(speed.Calculate(0, 10) == 6_V);
    CHECK(speed.Calculate(bad, 1) == 0_V);
    CHECK(position.Calculate({0, bad}, {1, 0}) == 0_V);
    CHECK_THROWS(LqrController::Velocity(2, 0, .25, 2, 20_ms));
    speed.UpdateLatencyCompensation(20_ms, 20_ms);
    const auto once = speed.Calculate(0, .1);
    speed.UpdateLatencyCompensation(20_ms, 20_ms);
    CHECK(speed.Calculate(0, .1) == once);
    double v = 0, x = 0, dx = 0;
    for (int i = 0; i < 300; ++i) {
        const double u = position.Calculate({x, dx}, {1, 0}).value();
        v += .02 * (speed.Calculate(v, 2).value() - 2 * v) / .5;
        x += dx * .02;
        dx += .02 * (u - 2 * dx) / .5;
    }
    CHECK(v == Approx(2).margin(.001));
    CHECK(x == Approx(1).margin(.001));
    CHECK(std::abs(dx) < .001);
}

TEST_CASE("Tilt correction projects signed deltas and rebases on reset") {
    TiltScaledOdometry odometry;
    wpi::math::SwerveModulePosition wheel{5_m, {}};
    auto flat = odometry.Update(wheel, {}, {});
    REQUIRE(flat);
    CHECK(flat->distance.value() == 5.);
    CHECK(flat->angle == wheel.angle);
    wheel.distance = 7_m;
    auto ramp = odometry.Update(wheel, 30_deg, {});
    REQUIRE(ramp);
    CHECK(ramp->distance.value() == Approx(5 + std::sqrt(3.)));
    wheel.angle = wpi::math::Rotation2d{45_deg};
    wheel.distance = -2_m;
    auto diagonal = TiltScaledOdometry::ProjectDelta(wheel, {}, 30_deg);
    REQUIRE(diagonal);
    CHECK(diagonal->distance.value() * diagonal->angle.Cos() == Approx(-std::sqrt(2.)));
    CHECK(diagonal->distance.value() * diagonal->angle.Sin() == Approx(-std::sqrt(1.5)));
    odometry.Reset();
    auto reset = odometry.Update(wheel, {}, {});
    REQUIRE(reset);
    CHECK(reset->distance == wheel.distance);
    CHECK_FALSE(odometry.Update(wheel, radian_t{bad}, {}));
    wheel.distance = meter_t{bad};
    CHECK_FALSE(odometry.Update(wheel, {}, {}));
}