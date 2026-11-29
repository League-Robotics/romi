// romi_sim -- the simulated robot as a real-time process (spec 15.2,
// docs/design/sim-control-protocol.md). The firmware core runs against the
// plant; the two serial ports are ptys; faults and ground truth go over TCP.
#include <errno.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <chrono>
#include <string>
#include <vector>

#include "romi_sim/bench_program.h"
#include "romi_sim/control.h"
#include "romi_sim/pty_link.h"
#include "romi_sim/sim_robot.h"

using namespace romi_sim;
using romi_fw::Port;

namespace {

// Sleep between firmware steps of the real-time loop, microseconds.
const useconds_t kLoopSleepUs = 250;

volatile sig_atomic_t g_quit = 0;
void on_signal(int) { g_quit = 1; }

struct Options {
  std::string usb_path = "/tmp/romi_usb";
  std::string uart_path = "/tmp/romi_uart";
  std::string control_host = "127.0.0.1";
  int control_port = 7777;
  std::string eeprom = "/tmp/romi_eeprom.bin";
  uint64_t seed = 1;
  bool usb = true, uart = true;
  double truth_rate = 50;
  bool ready_line = true;
  std::string program = "firmware";
};

void usage(FILE* f) {
  fprintf(f,
          "usage: romi_sim [--usb-pty PATH] [--uart-pty PATH] [--control-port N]\n"
          "                [--control-host ADDR] [--eeprom FILE] [--seed N]\n"
          "                [--no-usb] [--no-uart] [--truth-rate HZ] [--no-ready-line]\n"
          "                [--program firmware|bench]\n");
}

bool parse_args(int argc, char** argv, Options* o) {
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const bool has = i + 1 < argc;
    if (a == "--usb-pty" && has) o->usb_path = argv[++i];
    else if (a == "--uart-pty" && has) o->uart_path = argv[++i];
    else if (a == "--control-host" && has) o->control_host = argv[++i];
    else if (a == "--control-port" && has) o->control_port = atoi(argv[++i]);
    else if (a == "--eeprom" && has) o->eeprom = argv[++i];
    else if (a == "--seed" && has) o->seed = strtoull(argv[++i], nullptr, 10);
    else if (a == "--truth-rate" && has) o->truth_rate = atof(argv[++i]);
    else if (a == "--program" && has) o->program = argv[++i];
    else if (a == "--no-usb") o->usb = false;
    else if (a == "--no-uart") o->uart = false;
    else if (a == "--no-ready-line") o->ready_line = false;
    else if (a == "--help" || a == "-h") { usage(stdout); exit(0); }
    else { fprintf(stderr, "romi_sim: bad argument '%s'\n", a.c_str()); return false; }
  }
  if (o->control_port < 0 || o->control_port > 65535) return false;
  if (!(o->truth_rate > 0 && o->truth_rate <= 1000)) return false;
  if (o->program != "firmware" && o->program != "bench") return false;
  return true;
}

uint64_t wall_us() {
  using namespace std::chrono;
  return static_cast<uint64_t>(duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count());
}

}  // namespace

int main(int argc, char** argv) {
  Options opt;
  if (!parse_args(argc, argv, &opt)) { usage(stderr); return 2; }

  struct sigaction sa;
  memset(&sa, 0, sizeof(sa));
  sa.sa_handler = on_signal;  // no SA_RESTART: poll() wakes up
  sigaction(SIGTERM, &sa, nullptr);
  sigaction(SIGINT, &sa, nullptr);
  signal(SIGPIPE, SIG_IGN);

  SimConfig cfg;
  cfg.seed = opt.seed;
  cfg.eeprom_path = opt.eeprom;
  cfg.virtual_delays = false;  // delays happen in real time here
  SimRobot robot(cfg);

  BenchProgram bench;
  if (opt.program == "bench") robot.set_program(&bench);

  PtyLink links[romi_fw::kPortCount];
  const bool enabled[romi_fw::kPortCount] = {opt.usb, opt.uart};
  const std::string* paths[romi_fw::kPortCount] = {&opt.usb_path, &opt.uart_path};
  for (int p = 0; p < romi_fw::kPortCount; ++p) {
    if (!enabled[p]) continue;
    std::string err;
    if (!links[p].open_link(*paths[p], &err)) {
      fprintf(stderr, "romi_sim: cannot create port %s: %s\n", paths[p]->c_str(), err.c_str());
      return 3;
    }
  }

  ControlHandler handler(&robot, opt.program == "bench" ? &bench : nullptr, opt.truth_rate);
  ControlServer server(&handler, &robot);
  {
    std::string err;
    if (!server.listen_on(opt.control_host, opt.control_port, &err)) {
      fprintf(stderr, "romi_sim: %s\n", err.c_str());
      return 3;
    }
  }

  robot.start();

  if (opt.ready_line) {
    printf("READY usb=%s uart=%s control=%s:%d\n", opt.usb ? opt.usb_path.c_str() : "-",
           opt.uart ? opt.uart_path.c_str() : "-", opt.control_host.c_str(), server.port());
    fflush(stdout);
  }

  uint64_t last = wall_us();
  uint64_t hang_until = 0;
  uint8_t buf[512];
  while (!g_quit && !handler.shutdown_requested()) {
    std::vector<pollfd> fds;
    server.add_pollfds(&fds);
    // The pty masters are deliberately not polled: with no host side open
    // they report hangup continuously on some kernels, which would spin.
    // Firmware loop at a few kHz (ticket 019). The wheel loop runs a cycle on
    // the first firmware step at or after its period (4 ms at 250 Hz), so the
    // step interval is the cadence's jitter: poll(1 ms) really sleeps 1.1 to
    // 1.3 ms and turned a 4 ms period into about 5 ms. A control-channel
    // request still wakes us early.
    poll(fds.data(), static_cast<nfds_t>(fds.size()), 0);
    usleep(kLoopSleepUs);

    server.service();

    // Link faults requested over the control channel.
    const std::vector<SimRobot::LinkEvent> evs = robot.take_link_events();
    for (size_t i = 0; i < evs.size(); ++i) {
      const int p = static_cast<int>(evs[i].port);
      if (!enabled[p]) continue;
      std::string err;
      if (evs[i].open) {
        if (!links[p].is_open() && !links[p].reopen(&err))
          fprintf(stderr, "romi_sim: cannot reopen %s: %s\n", links[p].path().c_str(), err.c_str());
      } else {
        links[p].close_link();
      }
      Json e;
      e.type = Json::Object;
      e.obj["event"] = Json::make_str("link");
      e.obj["port"] = Json::make_str(p == 0 ? "usb" : "uart");
      e.obj["state"] = Json::make_str(evs[i].open ? "open" : "closed");
      server.broadcast(e);
    }

    // Host -> robot.
    for (int p = 0; p < romi_fw::kPortCount; ++p) {
      for (int guard = 0; guard < 16; ++guard) {
        const size_t n = links[p].read_bytes(buf, sizeof(buf));
        if (n == 0) break;
        robot.host_write(static_cast<Port>(p), buf, n);
      }
    }

    // Advance the robot to wall-clock time.
    const uint64_t now = wall_us();
    const uint32_t hang = robot.take_pending_hang_us();
    if (hang) hang_until = now + hang;
    uint64_t dt = now - last;
    last = now;
    if (dt > 60000000ULL) dt = 60000000ULL;
    if (now < hang_until) robot.coast(static_cast<uint32_t>(dt));
    else robot.tick(static_cast<uint32_t>(dt));

    // Robot -> host. A port nobody reads must not back up or block.
    for (int p = 0; p < romi_fw::kPortCount; ++p) {
      for (int guard = 0; guard < 16; ++guard) {
        const size_t n = robot.host_read(static_cast<Port>(p), buf, sizeof(buf));
        if (n == 0) break;
        links[p].write_bytes(buf, n);  // short write or error: bytes dropped
      }
    }

    server.emit_truth();

    const uint32_t delay = robot.loop_delay_us();
    if (delay) usleep(delay);
  }

  server.flush_and_close();
  return 0;
}
