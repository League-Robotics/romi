#include "romi_sim/pty_link.h"

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

namespace romi_sim {

bool PtyLink::open_link(const std::string& path, std::string* error) {
  close_link();
  path_ = path;
  const int fd = posix_openpt(O_RDWR | O_NOCTTY);
  if (fd < 0) { *error = std::string("posix_openpt: ") + strerror(errno); return false; }
  if (grantpt(fd) < 0 || unlockpt(fd) < 0) {
    *error = std::string("grantpt/unlockpt: ") + strerror(errno);
    ::close(fd);
    return false;
  }
  const char* name = ptsname(fd);
  if (!name) { *error = "ptsname failed"; ::close(fd); return false; }
  slave_ = name;

  // Raw mode: no echo, no line editing, no CR translation. Done through a
  // short-lived slave descriptor (the termios state belongs to the pty and
  // survives the close). Hosts may still change the settings; baud is ignored.
  const int sfd = ::open(slave_.c_str(), O_RDWR | O_NOCTTY);
  if (sfd >= 0) {
    struct termios t;
    if (tcgetattr(sfd, &t) == 0) {
      cfmakeraw(&t);
      tcsetattr(sfd, TCSANOW, &t);
    }
    ::close(sfd);
  }

  fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
  fcntl(fd, F_SETFD, FD_CLOEXEC);

  ::unlink(path.c_str());
  if (::symlink(slave_.c_str(), path.c_str()) < 0) {
    *error = "symlink " + path + ": " + strerror(errno);
    ::close(fd);
    return false;
  }
  fd_ = fd;
  return true;
}

void PtyLink::close_link() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

size_t PtyLink::read_bytes(uint8_t* buf, size_t max) {
  if (fd_ < 0) return 0;
  const ssize_t n = ::read(fd_, buf, max);
  return n > 0 ? static_cast<size_t>(n) : 0;  // EAGAIN / EIO (no listener): nothing
}

size_t PtyLink::write_bytes(const uint8_t* buf, size_t len) {
  if (fd_ < 0 || len == 0) return 0;
  const ssize_t n = ::write(fd_, buf, len);
  return n > 0 ? static_cast<size_t>(n) : 0;  // EAGAIN / EIO: dropped
}

}  // namespace romi_sim
