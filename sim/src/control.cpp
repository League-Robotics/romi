#include "romi_sim/control.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <math.h>
#include <string.h>

namespace romi_sim {

using romi_fw::Port;

namespace {

Json num(double v) { return Json::make_num(v); }

bool get_num(const Json& r, const char* key, double* out) {
  const Json* v = r.get(key);
  if (!v || v->type != Json::Number) return false;
  *out = v->num;
  return true;
}

bool get_bool(const Json& r, const char* key, bool* out) {
  const Json* v = r.get(key);
  if (!v || v->type != Json::Bool) return false;
  *out = v->b;
  return true;
}

bool get_str(const Json& r, const char* key, std::string* out) {
  const Json* v = r.get(key);
  if (!v || v->type != Json::String) return false;
  *out = v->str;
  return true;
}

// port: usb / uart / both -> bitmask (1 usb, 2 uart)
int parse_port(const Json& r) {
  std::string s;
  if (!get_str(r, "port", &s)) return 0;
  if (s == "usb") return 1;
  if (s == "uart") return 2;
  if (s == "both") return 3;
  return 0;
}

// dir: rx / tx / both -> bitmask (1 rx, 2 tx)
int parse_dir(const Json& r) {
  std::string s;
  if (!get_str(r, "dir", &s)) return 0;
  if (s == "rx") return 1;
  if (s == "tx") return 2;
  if (s == "both") return 3;
  return 0;
}

// wheel: left / right / both -> bitmask (1 left, 2 right)
int parse_wheel(const Json& r) {
  std::string s;
  if (!get_str(r, "wheel", &s)) return 0;
  if (s == "left") return 1;
  if (s == "right") return 2;
  if (s == "both") return 3;
  return 0;
}

}  // namespace

Json ControlHandler::fail(const Json* id, const std::string& message) const {
  Json j;
  j.type = Json::Object;
  if (id) j.obj["id"] = *id;
  j.obj["ok"] = Json::make_bool(false);
  j.obj["error"] = Json::make_str(message);
  return j;
}

Json ControlHandler::truth_event(const Truth& t) {
  Json j;
  j.type = Json::Object;
  j.obj["event"] = Json::make_str("truth");
  j.obj["t"] = num(t.t);
  j.obj["x"] = num(t.x);
  j.obj["y"] = num(t.y);
  j.obj["yaw"] = num(t.yaw);
  j.obj["vl"] = num(t.vl);
  j.obj["vr"] = num(t.vr);
  return j;
}

Json ControlHandler::state_object() const {
  Json s = truth_event(robot_->truth());
  s.obj.erase("event");
  s.obj["battery_mv"] = num(robot_->plant().battery_mv());
  s.obj["buttons"] = num(robot_->buttons_value());
  s.obj["leds"] = num(robot_->leds());
  s.obj["duty_l"] = num(robot_->duty_left());
  s.obj["duty_r"] = num(robot_->duty_right());
  s.obj["steps"] = num(static_cast<double>(robot_->steps()));
  s.obj["imu_fail"] = Json::make_bool(robot_->imu_fail());
  s.obj["loop_delay_ms"] = num(robot_->loop_delay_us() / 1000.0);
  if (bench_) {
    Json b;
    b.type = Json::Object;
    b.obj["enc_l"] = num(bench_->enc_l);
    b.obj["enc_r"] = num(bench_->enc_r);
    b.obj["imu_ok"] = Json::make_bool(bench_->imu_ok);
    Json g, a;
    g.type = a.type = Json::Array;
    for (int i = 0; i < 3; ++i) {
      g.arr.push_back(num(bench_->gyro[i]));
      a.arr.push_back(num(bench_->accel[i]));
    }
    b.obj["gyro"] = g;
    b.obj["accel"] = a;
    b.obj["battery_mv"] = num(bench_->battery_mv);
    b.obj["buttons"] = num(bench_->buttons);
    s.obj["bench"] = b;
  }
  return s;
}

Json ControlHandler::handle(const Json& r, ClientState* client) {
  const Json* id = r.get("id");
  if (!r.is_object()) return fail(id, "request must be a JSON object");
  std::string cmd;
  if (!get_str(r, "cmd", &cmd)) return fail(id, "missing 'cmd'");

  Json reply;
  reply.type = Json::Object;
  if (id) reply.obj["id"] = *id;
  reply.obj["ok"] = Json::make_bool(true);

  if (cmd == "subscribe") {
    bool on = true;
    if (!get_bool(r, "truth", &on)) return fail(id, "subscribe needs boolean 'truth'");
    double rate = default_rate_;
    if (r.get("rate_hz") && !get_num(r, "rate_hz", &rate)) return fail(id, "bad 'rate_hz'");
    if (on && !(rate > 0 && rate <= 1000)) return fail(id, "'rate_hz' must be in (0, 1000]");
    client->truth = on;
    client->truth_rate_hz = rate;
    client->truth_next_s = robot_->time_s();
  } else if (cmd == "state") {
    reply.obj["state"] = state_object();
  } else if (cmd == "reset") {
    bool eeprom = false;
    get_bool(r, "eeprom", &eeprom);
    robot_->reset(eeprom);
  } else if (cmd == "shutdown") {
    shutdown_ = true;
  } else if (cmd == "corrupt" || cmd == "drop") {
    const int ports = parse_port(r), dirs = parse_dir(r);
    double rate;
    if (!ports) return fail(id, "bad or missing 'port' (usb|uart|both)");
    if (!dirs) return fail(id, "bad or missing 'dir' (rx|tx|both)");
    if (!get_num(r, "rate", &rate) || rate < 0 || rate > 1) return fail(id, "'rate' must be 0..1");
    for (int p = 0; p < 2; ++p) {
      if (!(ports & (1 << p))) continue;
      LinkFaults& lf = robot_->link(static_cast<Port>(p));
      for (int d = 0; d < 2; ++d) {
        if (!(dirs & (1 << d))) continue;
        (cmd == "corrupt" ? lf.corrupt : lf.drop)[d] = rate;
      }
    }
  } else if (cmd == "link_close" || cmd == "link_open") {
    const int ports = parse_port(r);
    if (!ports) return fail(id, "bad or missing 'port' (usb|uart|both)");
    for (int p = 0; p < 2; ++p) {
      if (!(ports & (1 << p))) continue;
      if (cmd == "link_close") robot_->link_close(static_cast<Port>(p));
      else robot_->link_open(static_cast<Port>(p));
    }
  } else if (cmd == "stall") {
    const int wheels = parse_wheel(r);
    bool on;
    if (!wheels) return fail(id, "bad or missing 'wheel' (left|right|both)");
    if (!get_bool(r, "on", &on)) return fail(id, "stall needs boolean 'on'");
    Plant& pl = robot_->plant();
    pl.set_stall((wheels & 1) ? on : pl.stall_left(), (wheels & 2) ? on : pl.stall_right());
  } else if (cmd == "slip") {
    const int wheels = parse_wheel(r);
    double f;
    if (!wheels) return fail(id, "bad or missing 'wheel' (left|right|both)");
    if (!get_num(r, "factor", &f) || f < 0 || f > 1) return fail(id, "'factor' must be 0..1");
    Plant& pl = robot_->plant();
    pl.set_slip((wheels & 1) ? f : pl.slip_left(), (wheels & 2) ? f : pl.slip_right());
  } else if (cmd == "push") {
    double vx = 0, vy = 0, w = 0, dur = 30;
    const char* keys[] = {"vx", "vy", "omega", "duration_ms"};
    double* outs[] = {&vx, &vy, &w, &dur};
    for (int i = 0; i < 4; ++i) {
      if (r.get(keys[i]) && !get_num(r, keys[i], outs[i])) return fail(id, std::string("bad '") + keys[i] + "'");
    }
    if (dur <= 0) return fail(id, "'duration_ms' must be positive");
    robot_->plant().push(vx, vy, w, dur * 1e-3);
  } else if (cmd == "battery") {
    double mv;
    if (!get_num(r, "mv", &mv) || mv < 0 || mv > 65535) return fail(id, "'mv' must be 0..65535");
    robot_->set_battery_mv(static_cast<uint16_t>(mv));
  } else if (cmd == "buttons") {
    double m;
    if (!get_num(r, "mask", &m) || m < 0 || m > 7) return fail(id, "'mask' must be 0..7");
    robot_->set_buttons(static_cast<uint8_t>(m));
  } else if (cmd == "imu_fail") {
    bool on;
    if (!get_bool(r, "on", &on)) return fail(id, "imu_fail needs boolean 'on'");
    robot_->set_imu_fail(on);
  } else if (cmd == "loop_delay") {
    double ms;
    if (!get_num(r, "ms", &ms) || ms < 0 || ms > 10000) return fail(id, "'ms' must be 0..10000");
    robot_->set_loop_delay_us(static_cast<uint32_t>(ms * 1000.0 + 0.5));
  } else if (cmd == "loop_hang") {
    double ms;
    if (!get_num(r, "ms", &ms) || ms < 0 || ms > 60000) return fail(id, "'ms' must be 0..60000");
    robot_->loop_hang_us(static_cast<uint32_t>(ms * 1000.0 + 0.5));
  } else if (cmd == "faults_clear") {
    robot_->faults_clear();
  } else if (cmd == "motors") {  // additive: only with --program bench
    if (!bench_) return fail(id, "'motors' needs --program bench");
    double l, rr;
    if (!get_num(r, "left", &l) || !get_num(r, "right", &rr)) return fail(id, "motors needs 'left' and 'right'");
    bench_->set_duty(static_cast<int16_t>(l), static_cast<int16_t>(rr));
  } else {
    return fail(id, "unknown command '" + cmd + "'");
  }
  return reply;
}

// ---- TCP server ---------------------------------------------------------------

ControlServer::~ControlServer() {
  for (size_t i = 0; i < clients_.size(); ++i) ::close(clients_[i].fd);
  if (listen_fd_ >= 0) ::close(listen_fd_);
}

static void set_nonblock(int fd) { fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK); }

bool ControlServer::listen_on(const std::string& host, int port, std::string* error) {
  host_ = host;
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) { *error = std::string("socket: ") + strerror(errno); return false; }
  int one = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in addr;
  memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(port));
  if (inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1) {
    *error = "bad control host '" + host + "' (IPv4 address expected)";
    ::close(fd);
    return false;
  }
  if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 || ::listen(fd, 8) < 0) {
    *error = "control port " + std::to_string(port) + ": " + strerror(errno);
    ::close(fd);
    return false;
  }
  socklen_t len = sizeof(addr);
  getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len);
  port_ = ntohs(addr.sin_port);
  set_nonblock(fd);
  listen_fd_ = fd;
  return true;
}

void ControlServer::add_pollfds(std::vector<pollfd>* fds) const {
  pollfd p;
  p.events = POLLIN;
  p.revents = 0;
  if (listen_fd_ >= 0) { p.fd = listen_fd_; fds->push_back(p); }
  for (size_t i = 0; i < clients_.size(); ++i) { p.fd = clients_[i].fd; fds->push_back(p); }
}

void ControlServer::drop(size_t i) {
  ::close(clients_[i].fd);
  clients_.erase(clients_.begin() + static_cast<long>(i));
}

void ControlServer::queue(Client& c, const Json& j) {
  c.out += j.dump();
  c.out.push_back('\n');
}

void ControlServer::write_out(Client& c) {
  while (!c.out.empty()) {
    const ssize_t n = ::send(c.fd, c.out.data(), c.out.size(), 0);
    if (n > 0) { c.out.erase(0, static_cast<size_t>(n)); continue; }
    break;  // EAGAIN: try later; errors are noticed on the next read
  }
}

void ControlServer::service() {
  if (listen_fd_ >= 0) {
    for (;;) {
      const int fd = ::accept(listen_fd_, nullptr, nullptr);
      if (fd < 0) break;
      set_nonblock(fd);
      int one = 1;
      setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
#ifdef SO_NOSIGPIPE
      setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
      Client c;
      c.fd = fd;
      clients_.push_back(c);
    }
  }
  for (size_t i = 0; i < clients_.size();) {
    Client& c = clients_[i];
    bool dead = false;
    char buf[4096];
    for (;;) {
      const ssize_t n = ::recv(c.fd, buf, sizeof(buf), 0);
      if (n > 0) { c.in.append(buf, static_cast<size_t>(n)); if (c.in.size() > (1u << 20)) { dead = true; break; } continue; }
      if (n == 0) dead = true;
      break;  // 0 = closed; <0 = EAGAIN or error
    }
    size_t nl;
    while ((nl = c.in.find('\n')) != std::string::npos) {
      std::string line = c.in.substr(0, nl);
      c.in.erase(0, nl + 1);
      if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
      Json req, reply;
      std::string err;
      if (!json_parse(line, &req, &err)) {
        reply.type = Json::Object;
        reply.obj["ok"] = Json::make_bool(false);
        reply.obj["error"] = Json::make_str("bad JSON: " + err);
      } else {
        reply = handler_->handle(req, &c.state);
      }
      queue(c, reply);
    }
    write_out(c);
    if (c.out.size() > (4u << 20)) dead = true;  // reader too slow
    if (dead) { drop(i); continue; }
    ++i;
  }
}

void ControlServer::emit_truth() {
  const double now = robot_->time_s();
  const Json ev = ControlHandler::truth_event(robot_->truth());
  for (size_t i = 0; i < clients_.size(); ++i) {
    ClientState& s = clients_[i].state;
    if (!s.truth) continue;
    const double period = 1.0 / s.truth_rate_hz;
    if (now + 1e-9 < s.truth_next_s - 2 * period) s.truth_next_s = now;  // clock restarted
    if (now + 1e-9 < s.truth_next_s) continue;
    queue(clients_[i], ev);
    s.truth_next_s += period;
    if (s.truth_next_s < now - period) s.truth_next_s = now;  // do not burst-catch-up
    write_out(clients_[i]);
  }
}

void ControlServer::broadcast(const Json& event) {
  for (size_t i = 0; i < clients_.size(); ++i) {
    queue(clients_[i], event);
    write_out(clients_[i]);
  }
}

void ControlServer::flush_and_close() {
  for (size_t i = 0; i < clients_.size(); ++i) write_out(clients_[i]);
}

}  // namespace romi_sim
