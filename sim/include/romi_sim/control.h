// romi_sim/control.h -- the control channel (docs/design/sim-control-protocol.md).
//
// ControlHandler turns request objects into replies and applies them to the
// SimRobot (testable without sockets). ControlServer is the TCP line framing
// around it, plus the truth feed.
#ifndef ROMI_SIM_CONTROL_H
#define ROMI_SIM_CONTROL_H

#include <poll.h>

#include <string>
#include <vector>

#include "romi_sim/bench_program.h"
#include "romi_sim/json.h"
#include "romi_sim/sim_robot.h"

namespace romi_sim {

struct ClientState {
  bool truth = false;
  double truth_rate_hz = 50;
  double truth_next_s = 0;
};

class ControlHandler {
 public:
  // `bench` is non-null when running `--program bench`.
  ControlHandler(SimRobot* robot, BenchProgram* bench, double default_truth_rate_hz)
      : robot_(robot), bench_(bench), default_rate_(default_truth_rate_hz),
        shutdown_(false) {}

  // Handle one request. Always returns the reply object (with echoed id).
  Json handle(const Json& request, ClientState* client);

  bool shutdown_requested() const { return shutdown_; }
  Json state_object() const;
  static Json truth_event(const Truth& t);

 private:
  Json fail(const Json* id, const std::string& message) const;

  SimRobot* robot_;
  BenchProgram* bench_;
  double default_rate_;
  bool shutdown_;
};

class ControlServer {
 public:
  ControlServer(ControlHandler* handler, SimRobot* robot)
      : handler_(handler), robot_(robot), listen_fd_(-1), port_(0) {}
  ~ControlServer();

  bool listen_on(const std::string& host, int port, std::string* error);
  int port() const { return port_; }
  const std::string& host() const { return host_; }

  // Append the descriptors worth waking up for (listener, clients).
  void add_pollfds(std::vector<pollfd>* fds) const;
  // Accept, read and answer requests; flush output. Non-blocking.
  void service();
  // Send truth events to subscribed clients that are due, at the simulated time.
  void emit_truth();
  // Send an event line to every client.
  void broadcast(const Json& event);
  void flush_and_close();

 private:
  struct Client {
    int fd;
    std::string in, out;
    ClientState state;
  };
  void drop(size_t i);
  void queue(Client& c, const Json& j);
  void write_out(Client& c);

  ControlHandler* handler_;
  SimRobot* robot_;
  int listen_fd_;
  int port_;
  std::string host_;
  std::vector<Client> clients_;
};

}  // namespace romi_sim

#endif  // ROMI_SIM_CONTROL_H
