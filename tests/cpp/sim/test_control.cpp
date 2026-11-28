// The control-channel command layer (no sockets): every documented command and
// its error cases, applied to a stepped SimRobot. The real TCP/pty process is
// exercised by python/romi_simtools/tests.
#include <math.h>

#include "doctest/doctest.h"
#include "romi_sim/bench_program.h"
#include "romi_sim/control.h"
#include "romi_sim/json.h"
#include "romi_sim/sim_robot.h"

using romi_fw::Port;
using romi_sim::BenchProgram;
using romi_sim::ClientState;
using romi_sim::ControlHandler;
using romi_sim::Json;
using romi_sim::SimRobot;

namespace {
struct Rig {
  BenchProgram bench;
  SimRobot robot;
  ControlHandler handler;
  ClientState client;
  Rig() : handler(&robot, &bench, 50) {
    robot.set_program(&bench);
    robot.start();
  }
  Json send(const char* line) {
    Json req, reply;
    std::string err;
    REQUIRE_MESSAGE(romi_sim::json_parse(line, &req, &err), line);
    return handler.handle(req, &client);
  }
  bool ok(const char* line) {
    const Json r = send(line);
    const Json* o = r.get("ok");
    return o && o->b;
  }
};
}  // namespace

TEST_CASE("json: round trip and errors") {
  Json j;
  std::string err;
  REQUIRE(romi_sim::json_parse("{\"a\": [1, 2.5, -3e2], \"b\": {\"c\": \"x\\ny\"}, \"d\": null, \"e\": true}", &j, &err));
  CHECK(j.get("a")->arr.size() == 3);
  CHECK(j.get("a")->arr[2].num == -300);
  CHECK(j.get("b")->get("c")->str == "x\ny");
  Json k;
  REQUIRE(romi_sim::json_parse(j.dump(), &k, &err));
  CHECK(k.dump() == j.dump());
  CHECK(!romi_sim::json_parse("{\"a\": }", &j, &err));
  CHECK(!romi_sim::json_parse("{\"a\": 1} x", &j, &err));
  CHECK(!romi_sim::json_parse("{\"a\": \"unterminated", &j, &err));
}

TEST_CASE("control: ids are echoed, errors reported") {
  Rig r;
  Json a = r.send("{\"id\": 7, \"cmd\": \"faults_clear\"}");
  CHECK(a.get("id")->num == 7);
  CHECK(a.get("ok")->b);
  Json b = r.send("{\"id\": \"abc\", \"cmd\": \"foo\"}");
  CHECK(b.get("id")->str == "abc");
  CHECK(!b.get("ok")->b);
  CHECK(b.get("error")->str.find("unknown command 'foo'") != std::string::npos);
  CHECK(!r.ok("{\"cmd\": \"corrupt\", \"port\": \"nope\", \"dir\": \"rx\", \"rate\": 0.1}"));
  CHECK(!r.ok("{\"cmd\": \"corrupt\", \"port\": \"usb\", \"dir\": \"rx\", \"rate\": 2}"));
  CHECK(!r.ok("{\"cmd\": \"stall\", \"wheel\": \"middle\", \"on\": true}"));
  CHECK(!r.ok("{\"cmd\": \"slip\", \"wheel\": \"left\", \"factor\": 1.5}"));
  CHECK(!r.ok("{\"id\": 1}"));
}

TEST_CASE("control: corrupt and drop set the link fault rates") {
  Rig r;
  CHECK(r.ok("{\"cmd\":\"corrupt\",\"port\":\"usb\",\"dir\":\"rx\",\"rate\":0.25}"));
  CHECK(r.robot.link(Port::Usb).corrupt[0] == 0.25);
  CHECK(r.robot.link(Port::Usb).corrupt[1] == 0);
  CHECK(r.robot.link(Port::Uart).corrupt[0] == 0);
  CHECK(r.ok("{\"cmd\":\"drop\",\"port\":\"both\",\"dir\":\"both\",\"rate\":0.5}"));
  CHECK(r.robot.link(Port::Uart).drop[1] == 0.5);
  CHECK(r.robot.link(Port::Usb).drop[0] == 0.5);
  CHECK(r.ok("{\"cmd\":\"corrupt\",\"port\":\"uart\",\"dir\":\"tx\",\"rate\":0}"));
  CHECK(r.robot.link(Port::Uart).corrupt[1] == 0);
}

TEST_CASE("control: link_close and link_open") {
  Rig r;
  CHECK(r.ok("{\"cmd\":\"link_close\",\"port\":\"uart\"}"));
  CHECK(r.robot.link(Port::Uart).closed);
  CHECK(!r.robot.link(Port::Usb).closed);
  CHECK(r.ok("{\"cmd\":\"link_open\",\"port\":\"uart\"}"));
  CHECK(!r.robot.link(Port::Uart).closed);
}

TEST_CASE("control: stall, slip, push, battery, buttons, imu_fail, loop faults") {
  Rig r;
  CHECK(r.ok("{\"cmd\":\"stall\",\"wheel\":\"left\",\"on\":true}"));
  CHECK(r.robot.plant().stall_left());
  CHECK(!r.robot.plant().stall_right());
  CHECK(r.ok("{\"cmd\":\"stall\",\"wheel\":\"both\",\"on\":false}"));
  CHECK(!r.robot.plant().stall_left());

  CHECK(r.ok("{\"cmd\":\"slip\",\"wheel\":\"right\",\"factor\":0.3}"));
  CHECK(r.robot.plant().slip_right() == 0.3);
  CHECK(r.robot.plant().slip_left() == 1.0);

  CHECK(r.ok("{\"cmd\":\"push\",\"vx\":0.5,\"omega\":1}"));
  r.robot.run_for(0.5);
  CHECK(r.robot.truth().x > 0.03);
  CHECK(r.robot.truth().yaw > 0.05);

  CHECK(r.ok("{\"cmd\":\"battery\",\"mv\":6100}"));
  r.robot.run_for(0.01);
  CHECK(r.bench.battery_mv == 6100);
  CHECK(!r.ok("{\"cmd\":\"battery\",\"mv\":-1}"));

  CHECK(r.ok("{\"cmd\":\"buttons\",\"mask\":3}"));
  r.robot.run_for(0.01);
  CHECK(r.bench.buttons == 3);
  CHECK(!r.ok("{\"cmd\":\"buttons\",\"mask\":8}"));

  CHECK(r.ok("{\"cmd\":\"imu_fail\",\"on\":true}"));
  r.robot.run_for(0.01);
  CHECK(!r.bench.imu_ok);

  CHECK(r.ok("{\"cmd\":\"loop_delay\",\"ms\":2.5}"));
  CHECK(r.robot.loop_delay_us() == 2500);
  CHECK(r.ok("{\"cmd\":\"loop_hang\",\"ms\":100}"));
  r.bench.max_gap_us = 0;
  r.robot.run_for(0.3);
  CHECK(r.bench.max_gap_us >= 100000);

  CHECK(r.ok("{\"cmd\":\"faults_clear\"}"));
  CHECK(r.robot.loop_delay_us() == 0);
  CHECK(!r.robot.imu_fail());
  CHECK(r.robot.plant().slip_right() == 1.0);
}

TEST_CASE("control: state, subscribe, reset, shutdown") {
  Rig r;
  r.ok("{\"cmd\":\"motors\",\"left\":500,\"right\":500}");
  r.robot.run_for(0.5);
  const Json s = r.send("{\"id\":2,\"cmd\":\"state\"}");
  const Json* st = s.get("state");
  REQUIRE(st);
  for (const char* k : {"t", "x", "y", "yaw", "vl", "vr", "battery_mv", "steps"}) CHECK_MESSAGE(st->get(k), k);
  CHECK(st->get("x")->num > 0.05);
  CHECK(st->get("t")->num == doctest::Approx(0.5));

  CHECK(!r.client.truth);
  CHECK(r.ok("{\"cmd\":\"subscribe\",\"truth\":true,\"rate_hz\":20}"));
  CHECK(r.client.truth);
  CHECK(r.client.truth_rate_hz == 20);
  CHECK(!r.ok("{\"cmd\":\"subscribe\",\"truth\":true,\"rate_hz\":0}"));
  CHECK(r.ok("{\"cmd\":\"subscribe\",\"truth\":false}"));
  CHECK(!r.client.truth);

  CHECK(r.ok("{\"cmd\":\"reset\"}"));
  CHECK(r.robot.truth().x == 0.0);

  CHECK(!r.handler.shutdown_requested());
  CHECK(r.ok("{\"cmd\":\"shutdown\"}"));
  CHECK(r.handler.shutdown_requested());
}

TEST_CASE("control: truth event carries the documented fields") {
  Rig r;
  r.robot.run_for(0.1);
  const Json ev = ControlHandler::truth_event(r.robot.truth());
  CHECK(ev.get("event")->str == "truth");
  for (const char* k : {"t", "x", "y", "yaw", "vl", "vr"}) CHECK_MESSAGE(ev.get(k), k);
  CHECK(ev.get("t")->num == doctest::Approx(0.1));
}
