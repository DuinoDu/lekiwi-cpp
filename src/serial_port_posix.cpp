#include "lekiwi/serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>

#ifdef __APPLE__
#include <IOKit/serial/ioss.h>
#endif

namespace lekiwi {

SerialPort::~SerialPort() { close(); }

bool SerialPort::open(const std::string& path, int baud_rate, std::string& err) {
  close();
  fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    err = "无法打开串口 " + path + ": " + std::strerror(errno);
    last_err_ = err;
    return false;
  }
  // Exclusive lock so two controllers cannot share the bus.
  ::ioctl(fd_, TIOCEXCL);

  struct termios tio {};
  if (tcgetattr(fd_, &tio) != 0) {
    err = std::string("tcgetattr 失败: ") + std::strerror(errno);
    ::close(fd_);
    fd_ = -1;
    return false;
  }
  cfmakeraw(&tio);
  tio.c_cflag |= (CLOCAL | CREAD);
#ifdef CRTSCTS
  tio.c_cflag &= ~CRTSCTS;
#endif
  tio.c_iflag &= ~(IXON | IXOFF | IXANY);
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
#ifdef B115200
  cfsetispeed(&tio, B115200);
  cfsetospeed(&tio, B115200);
#endif
  if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
    err = std::string("tcsetattr 失败: ") + std::strerror(errno);
    ::close(fd_);
    fd_ = -1;
    return false;
  }

#ifdef __APPLE__
  speed_t speed = static_cast<speed_t>(baud_rate);
  if (::ioctl(fd_, IOSSIOSPEED, &speed) != 0) {
    // PTYs and non-USB serial devices do not implement IOSSIOSPEED (ENOTTY/EINVAL).
    // Real CH343 USB adapters support it; tolerate ENOTTY so loopback tests can run.
    int saved = errno;
    if (saved != ENOTTY && saved != EINVAL) {
      err = std::string("IOSSIOSPEED 设置波特率失败: ") + std::strerror(saved);
      ::close(fd_);
      fd_ = -1;
      return false;
    }
  }
#else
  speed_t bs = B1000000;
  switch (baud_rate) {
    case 1000000: bs = B1000000; break;
    case 500000: bs = B500000; break;
    case 115200: bs = B115200; break;
    default: break;
  }
  if (cfsetispeed(&tio, bs) != 0 || cfsetospeed(&tio, bs) != 0 ||
      tcsetattr(fd_, TCSANOW, &tio) != 0) {
    err = std::string("Linux 设置波特率失败: ") + std::strerror(errno);
    ::close(fd_);
    fd_ = -1;
    return false;
  }
#endif

  ::tcflush(fd_, TCIOFLUSH);
  last_err_.clear();
  return true;
}

void SerialPort::close() {
  if (fd_ >= 0) {
    ::ioctl(fd_, TIOCNXCL);
    ::close(fd_);
    fd_ = -1;
  }
}

bool SerialPort::writeAll(const uint8_t* data, size_t len, std::string& err) {
  size_t off = 0;
  auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
  while (off < len) {
    ssize_t n = ::write(fd_, data + off, len - off);
    if (n > 0) {
      off += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
      err = std::string("串口写入失败: ") + std::strerror(errno);
      last_err_ = err;
      return false;
    }
    int remain = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count());
    if (remain <= 0) {
      err = "串口写入超时";
      last_err_ = err;
      return false;
    }
    struct pollfd pfd {fd_, POLLOUT, 0};
    ::poll(&pfd, 1, remain > 50 ? 50 : remain);
  }
  return true;
}

int SerialPort::readSome(uint8_t* buf, size_t len, int timeout_ms) {
  auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (true) {
    ssize_t n = ::read(fd_, buf, len);
    if (n > 0) return static_cast<int>(n);
    if (n == 0 || (n < 0 && errno == EINTR)) {
      // continue polling
    } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
      last_err_ = std::string("串口读取失败: ") + std::strerror(errno);
      return -1;
    }
    int remain = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count());
    if (remain <= 0) return 0;
    struct pollfd pfd {fd_, POLLIN, 0};
    int r = ::poll(&pfd, 1, remain > 20 ? 20 : remain);
    if (r < 0 && errno != EINTR) {
      last_err_ = std::string("串口 poll 失败: ") + std::strerror(errno);
      return -1;
    }
  }
}

void SerialPort::flushRx() {
  if (fd_ >= 0) ::tcflush(fd_, TCIFLUSH);
}

}  // namespace lekiwi
