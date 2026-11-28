// Plant unit tests (spec 15.2): the physics, without Hal or firmware.
#include <math.h>

#include "doctest/doctest.h"
#include "romi_sim/plant.h"

using romi_sim::Plant;
using romi_sim::PlantParams;

namespace {
double steady_speed(const PlantParams& p, int duty, double battery_mv) {
  return (duty - p.dead_band_duty) / (1000.0 - p.dead_band_duty) * p.max_speed_mps *
         (battery_mv / p.nominal_battery_mv);
}
// Distance covered by a first-order lag toward v after t seconds from rest.
double lag_distance(double v, double tau, double t) { return v * (t - tau * (1 - exp(-t / tau))); }
}  // namespace

TEST_CASE("plant: first-order step response") {
  PlantParams p;
  Plant plant(p);
  plant.set_duty(500, 500);
  const double target = steady_speed(p, 500, p.nominal_battery_mv);
  plant.step(p.tau_s);
  CHECK(plant.wheel_speed_left() == doctest::Approx(target * (1 - exp(-1.0))).epsilon(1e-6));
  CHECK(plant.wheel_speed_right() == doctest::Approx(target * (1 - exp(-1.0))).epsilon(1e-6));
  plant.step(4 * p.tau_s);  // five time constants in total
  CHECK(plant.wheel_speed_left() == doctest::Approx(target * (1 - exp(-5.0))).epsilon(1e-6));
  plant.step(2.0);
  CHECK(plant.wheel_speed_left() == doctest::Approx(target).epsilon(1e-6));
  // and back to rest
  plant.set_duty(0, 0);
  plant.step(p.tau_s);
  CHECK(plant.wheel_speed_left() == doctest::Approx(target * exp(-1.0)).epsilon(1e-4));
}

TEST_CASE("plant: duty is clamped and negative duty drives backwards") {
  PlantParams p;
  Plant plant(p);
  plant.set_duty(5000, -5000);
  plant.step(2.0);
  CHECK(plant.wheel_speed_left() == doctest::Approx(p.max_speed_mps).epsilon(1e-4));
  CHECK(plant.wheel_speed_right() == doctest::Approx(-p.max_speed_mps).epsilon(1e-4));
}

TEST_CASE("plant: dead band") {
  PlantParams p;
  Plant plant(p);
  const int db = static_cast<int>(p.dead_band_duty);
  plant.set_duty(db, -db);
  plant.step(1.0);
  CHECK(plant.wheel_speed_left() == 0.0);
  CHECK(plant.wheel_speed_right() == 0.0);
  plant.set_duty(db + 20, -db - 20);
  plant.step(1.0);
  CHECK(plant.wheel_speed_left() > 0.0);
  CHECK(plant.wheel_speed_right() < 0.0);
  CHECK(plant.wheel_speed_left() == doctest::Approx(steady_speed(p, db + 20, 7500)).epsilon(1e-3));
}

TEST_CASE("plant: battery scaling and left/right mismatch") {
  PlantParams p;
  p.gain_right = 0.9;
  Plant plant(p);
  plant.set_battery_mv(6000);
  plant.set_duty(800, 800);
  plant.step(2.0);
  CHECK(plant.wheel_speed_left() == doctest::Approx(steady_speed(p, 800, 6000)).epsilon(1e-4));
  CHECK(plant.wheel_speed_right() == doctest::Approx(0.9 * steady_speed(p, 800, 6000)).epsilon(1e-4));
}

TEST_CASE("plant: encoders are whole counts and follow wheel travel") {
  PlantParams p;
  {  // less than one count of travel reads zero
    Plant plant(p);
    plant.set_duty(70, 70);
    plant.step(0.001);
    CHECK(plant.encoder_left() == 0);
    CHECK(plant.encoder_right() == 0);
  }
  {  // reverse travel counts down
    Plant plant(p);
    plant.set_duty(-600, -600);
    plant.step(1.0);
    CHECK(plant.encoder_left() < -1000);
  }
  // Counts never decrease while driving forward and rise by at most 2 per ms.
  Plant q(p);
  q.set_duty(400, 400);
  int32_t prev = 0;
  for (int i = 0; i < 2000; ++i) {
    q.step(0.001);
    const int32_t now = q.encoder_left();
    CHECK(now >= prev);
    CHECK(now - prev <= 2);
    prev = now;
  }
  // The total equals the travelled distance times counts_per_m (floor, so
  // within one count).
  const double metres = lag_distance(steady_speed(p, 400, 7500), p.tau_s, 2.0);
  CHECK(static_cast<double>(prev) == doctest::Approx(metres * p.counts_per_m).epsilon(1e-3));
  CHECK(std::fabs(prev - metres * p.counts_per_m) < 1.0 + 1e-6);
}

TEST_CASE("plant: encoder counts wrap through 32 bits") {
  PlantParams p;
  p.counts_per_m = 2e9;  // so many counts that a short run passes 2^32
  Plant plant(p);
  plant.set_duty(1000, 1000);
  plant.step(4.0);
  const int32_t l = plant.encoder_left();
  CHECK(l == plant.encoder_right());
  const double total = lag_distance(p.max_speed_mps, p.tau_s, 4.0) * 2e9;
  CHECK(total > 4294967296.0);  // really wrapped
  // equal modulo 2^32, to within the integration error
  const int32_t diff = static_cast<int32_t>(static_cast<uint32_t>(l) - static_cast<uint32_t>(static_cast<int64_t>(floor(total))));
  CHECK(std::abs(diff) < 200000);
}

TEST_CASE("plant: straight line pose matches the closed form") {
  PlantParams p;
  Plant plant(p);
  plant.set_duty(700, 700);
  const double v = steady_speed(p, 700, p.nominal_battery_mv);
  plant.step(1.5);
  CHECK(plant.pose().x == doctest::Approx(lag_distance(v, p.tau_s, 1.5)).epsilon(1e-6));
  CHECK(std::fabs(plant.pose().y) < 1e-9);
  CHECK(std::fabs(plant.pose().yaw) < 1e-9);
  CHECK(plant.time_s() == doctest::Approx(1.5));
}

TEST_CASE("plant: turning pose matches the closed-form arc") {
  PlantParams p;
  Plant plant(p);
  plant.set_duty(400, 800);
  const double vl = steady_speed(p, 400, 7500), vr = steady_speed(p, 800, 7500);
  const double t = 2.0;
  // Both wheels share the same lag, so the path is a circle of constant
  // curvature traversed with the lagged arc length.
  const double s = lag_distance(0.5 * (vl + vr), p.tau_s, t);
  const double kappa = (vr - vl) / p.wheel_base_m / (0.5 * (vl + vr));
  const double theta = kappa * s;
  plant.step(t);
  CHECK(plant.pose().yaw == doctest::Approx(theta).epsilon(1e-5));
  CHECK(plant.pose().x == doctest::Approx(sin(theta) / kappa).epsilon(1e-4));
  CHECK(plant.pose().y == doctest::Approx((1 - cos(theta)) / kappa).epsilon(1e-4));
  CHECK(plant.pose().yaw > 0);  // right wheel faster: counter-clockwise
}

TEST_CASE("plant: spin in place") {
  PlantParams p;
  Plant plant(p);
  plant.set_duty(-500, 500);
  plant.step(3.0);
  CHECK(std::fabs(plant.pose().x) < 1e-6);
  CHECK(std::fabs(plant.pose().y) < 1e-6);
  const double v = steady_speed(p, 500, 7500);
  CHECK(plant.pose().yaw == doctest::Approx(2 * lag_distance(v, p.tau_s, 3.0) / p.wheel_base_m).epsilon(1e-6));
}

TEST_CASE("plant: gyro bias and noise statistics") {
  PlantParams p;
  Plant plant(p, 42);
  const int n = 20000;
  double sum[3] = {0, 0, 0}, sq[3] = {0, 0, 0};
  for (int i = 0; i < n; ++i) {
    int16_t g[3], a[3];
    plant.read_imu(g, a);
    for (int k = 0; k < 3; ++k) {
      sum[k] += g[k];
      sq[k] += static_cast<double>(g[k]) * g[k];
    }
  }
  const double lsb_dps = 8.75e-3;
  for (int k = 0; k < 3; ++k) {
    const double mean = sum[k] / n;
    const double sd = sqrt(sq[k] / n - mean * mean);
    CHECK(std::fabs(mean * lsb_dps - p.gyro_bias_dps[k]) < 0.01);
    CHECK(sd * lsb_dps == doctest::Approx(p.gyro_noise_dps).epsilon(0.05));
  }
}

TEST_CASE("plant: gyro z follows yaw rate (left turn is positive)") {
  PlantParams p;
  p.gyro_noise_dps = 0;
  for (int k = 0; k < 3; ++k) p.gyro_bias_dps[k] = 0;
  Plant plant(p);
  plant.set_duty(300, 700);
  plant.step(2.0);
  int16_t g[3], a[3];
  plant.read_imu(g, a);
  const double w = (steady_speed(p, 700, 7500) - steady_speed(p, 300, 7500)) / p.wheel_base_m;
  CHECK(g[2] * 8.75e-3 == doctest::Approx(w * 57.29577951).epsilon(1e-3));
  CHECK(g[2] > 0);
  CHECK(g[0] == 0);
  CHECK(g[1] == 0);
}

TEST_CASE("plant: accelerometer sees gravity, tilt and linear acceleration") {
  PlantParams p;
  p.accel_noise_g = 0;
  const double lsb_g = 61e-6;
  {  // level, at rest: +1 g on z
    Plant plant(p);
    int16_t g[3], a[3];
    plant.read_imu(g, a);
    CHECK(a[0] == 0);
    CHECK(a[1] == 0);
    CHECK(a[2] * lsb_g == doctest::Approx(1.0).epsilon(1e-3));
  }
  {  // nose up by 0.1 rad: part of gravity appears on +x, magnitude stays 1 g
    PlantParams q = p;
    q.pitch_rad = 0.1;
    Plant plant(q);
    int16_t g[3], a[3];
    plant.read_imu(g, a);
    CHECK(a[0] * lsb_g == doctest::Approx(sin(0.1)).epsilon(1e-3));
    CHECK(a[2] * lsb_g == doctest::Approx(cos(0.1)).epsilon(1e-3));
    const double mag = sqrt(double(a[0]) * a[0] + double(a[1]) * a[1] + double(a[2]) * a[2]) * lsb_g;
    CHECK(mag == doctest::Approx(1.0).epsilon(1e-3));
  }
  {  // left side up by 0.2 rad: +y
    PlantParams q = p;
    q.roll_rad = 0.2;
    Plant plant(q);
    int16_t g[3], a[3];
    plant.read_imu(g, a);
    CHECK(a[1] * lsb_g == doctest::Approx(sin(0.2)).epsilon(1e-3));
    CHECK(a[2] * lsb_g == doctest::Approx(cos(0.2)).epsilon(1e-3));
  }
  {  // accelerating forward: +x acceleration, then none once at speed
    Plant plant(p);
    plant.set_duty(800, 800);
    plant.step(0.002);
    double gy[3], ac[3];
    plant.ideal_imu(gy, ac);
    CHECK(ac[0] > 1.0);
    plant.step(3.0);
    plant.ideal_imu(gy, ac);
    CHECK(std::fabs(ac[0]) < 1e-3);
    CHECK(ac[2] == doctest::Approx(Plant::kGravity).epsilon(1e-6));
  }
  {  // turning left at speed: centripetal acceleration toward +y
    Plant plant(p);
    plant.set_duty(400, 800);
    plant.step(2.0);
    double gy[3], ac[3];
    plant.ideal_imu(gy, ac);
    CHECK(ac[1] > 0.1);
  }
}

TEST_CASE("plant: noise is repeatable for a seed") {
  PlantParams p;
  Plant a(p, 7), b(p, 7), c(p, 8);
  int16_t ga[3], aa[3], gb[3], ab[3], gc[3], ac[3];
  bool differs = false;
  for (int i = 0; i < 100; ++i) {
    a.read_imu(ga, aa);
    b.read_imu(gb, ab);
    c.read_imu(gc, ac);
    CHECK(ga[2] == gb[2]);
    CHECK(aa[0] == ab[0]);
    if (ga[2] != gc[2]) differs = true;
  }
  CHECK(differs);
}

TEST_CASE("plant: stall holds a wheel; slip keeps counting but not moving") {
  PlantParams p;
  {
    Plant plant(p);
    plant.set_stall(true, false);
    plant.set_duty(600, 600);
    plant.step(1.0);
    CHECK(plant.wheel_speed_left() == 0.0);
    CHECK(plant.encoder_left() == 0);
    CHECK(plant.encoder_right() > 1000);
    CHECK(plant.pose().yaw > 0);  // only the right wheel drives: turns left
  }
  {
    Plant ref(p), slip(p);
    slip.set_slip(0.5, 0.5);
    ref.set_duty(600, 600);
    slip.set_duty(600, 600);
    ref.step(1.0);
    slip.step(1.0);
    CHECK(slip.encoder_left() == ref.encoder_left());
    CHECK(slip.pose().x == doctest::Approx(0.5 * ref.pose().x).epsilon(1e-9));
  }
}

TEST_CASE("plant: push adds velocity the wheels did not cause, and decays") {
  PlantParams p;
  p.gyro_noise_dps = 0;
  for (int k = 0; k < 3; ++k) p.gyro_bias_dps[k] = 0;
  Plant plant(p);
  plant.push(0.3, 0, 0, 0.03);
  double gy[3], ac[3];
  plant.step(0.001);
  plant.ideal_imu(gy, ac);
  CHECK(ac[0] == doctest::Approx(0.3 / 0.03).epsilon(0.05));  // accel pulse
  plant.step(2.0);
  CHECK(plant.encoder_left() == 0);  // encoders never saw it
  // distance = v0 * tau (exponential decay), a little less after 2 s
  CHECK(plant.pose().x == doctest::Approx(0.3 * p.push_decay_tau_s).epsilon(0.01));
  plant.ideal_imu(gy, ac);
  CHECK(std::fabs(ac[0]) < 0.05);  // pulse is over

  Plant spin(p);
  spin.push(0, 0, 2.0, 0.03);
  spin.step(0.001);
  spin.ideal_imu(gy, ac);
  CHECK(gy[2] == doctest::Approx(2.0).epsilon(0.02));
}
