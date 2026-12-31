#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

namespace lekiwi {

// Cross-platform POSIX serial port (Linux B1000000, macOS IOSSIOSPEED).
// Not thread-safe by design: owned exclusively by the controller thread.
class SerialPort {
 public:
  SerialPort() = default;
  ~SerialPort();
  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;

  bool open(const std::string& path, int baud_rate, std::string& err);
  void close();
  bool isOpen() const { return fd_ >= 0; }

  bool writeAll(const uint8_t* data, size_t len, std::string& err);
  // Read up to len bytes within timeout_ms. Returns number of bytes read (0 on timeout), -1 on error.
  int readSome(uint8_t* buf, size_t len, int timeout_ms);
  void flushRx();
  const std::string& lastError() const { return last_err_; }

 private:
  int fd_ = -1;
  std::string last_err_;
};

}  // namespace lekiwi
