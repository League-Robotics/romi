// romi_sim/pty_link.h -- one serial port of the real-time process: a
// pseudo-terminal whose slave side is reachable through a symlink at a
// configurable path. The host opens the symlink like a serial device.
#ifndef ROMI_SIM_PTY_LINK_H
#define ROMI_SIM_PTY_LINK_H

#include <stddef.h>
#include <stdint.h>

#include <string>

namespace romi_sim {

class PtyLink {
 public:
  PtyLink() : fd_(-1) {}
  ~PtyLink() { close_link(); }

  // Create the pty and the symlink `path` (an existing file/link is replaced).
  bool open_link(const std::string& path, std::string* error);
  // Close the master (the host side sees hangup / I/O errors) and remove the
  // symlink target's master; the symlink path stays so open_link can reuse it.
  void close_link();
  // Re-create the pty at the same path.
  bool reopen(std::string* error) { return open_link(path_, error); }

  bool is_open() const { return fd_ >= 0; }
  int fd() const { return fd_; }
  const std::string& path() const { return path_; }

  // Non-blocking read of bytes the host wrote. Returns 0 if none.
  size_t read_bytes(uint8_t* buf, size_t max);
  // Non-blocking write. Returns bytes accepted; the rest are dropped by the
  // caller (nobody listening, or the pty buffer is full).
  size_t write_bytes(const uint8_t* buf, size_t len);

 private:
  int fd_;
  std::string path_;
  std::string slave_;
};

}  // namespace romi_sim

#endif  // ROMI_SIM_PTY_LINK_H
