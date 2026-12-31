#pragma once
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include "lekiwi/serial_port.hpp"

namespace lekiwi {

struct RegSpec {
  int addr;
  int size;
  bool sign_mag;
  int sign_bit;
};

const RegSpec* findReg(const std::string& reg_name);
int64_t decodeRegValue(uint64_t raw, const RegSpec& spec);
uint64_t encodeRegValue(int64_t value, const RegSpec& spec);

uint8_t feetechChecksum(uint8_t id, uint8_t length, const uint8_t* body, size_t body_len);
std::vector<uint8_t> buildInstructionPacket(uint8_t id, uint8_t instr, const std::vector<uint8_t>& params);

// Abstract bus interface: Controller is the sole caller (runs on controller thread).
class IBus {
 public:
  virtual ~IBus() = default;
  virtual bool open(const std::string& port, std::string& err) = 0;
  virtual void close(bool disable_torque = true) = 0;
  virtual bool isOpen() const = 0;

  virtual bool writeReg(int id, const std::string& reg, int64_t value, int num_retry, std::string& err) = 0;
  virtual bool readReg(int id, const std::string& reg, int num_retry, int64_t& out, std::string& err) = 0;
  virtual bool syncWriteReg(const std::string& reg, const std::vector<int>& ids,
                            const std::vector<int64_t>& values, std::string& err) = 0;
  virtual bool syncReadReg(const std::string& reg, const std::vector<int>& ids,
                           std::vector<int64_t>& out, int num_retry, std::string& err) = 0;
};

class SerialFeetechBus : public IBus {
 public:
  explicit SerialFeetechBus(int timeout_ms = 30);
  ~SerialFeetechBus() override;

  bool open(const std::string& port, std::string& err) override;
  void close(bool disable_torque = true) override;
  bool isOpen() const override { return serial_.isOpen(); }

  bool writeReg(int id, const std::string& reg, int64_t value, int num_retry, std::string& err) override;
  bool readReg(int id, const std::string& reg, int num_retry, int64_t& out, std::string& err) override;
  bool syncWriteReg(const std::string& reg, const std::vector<int>& ids,
                    const std::vector<int64_t>& values, std::string& err) override;
  bool syncReadReg(const std::string& reg, const std::vector<int>& ids,
                   std::vector<int64_t>& out, int num_retry, std::string& err) override;

 private:
  // Reads one valid status packet. expected_id < 0 means wildcard (accept any ID).
  bool readStatusPacket(int timeout_ms, int expected_id, std::vector<uint8_t>& params,
                        uint8_t& err_byte, int& out_id);

  SerialPort serial_;
  std::deque<uint8_t> rx_;
  int default_timeout_ms_ = 30;
};

}  // namespace lekiwi
