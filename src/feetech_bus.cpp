#include "lekiwi/feetech_bus.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <map>
#include <set>
#include <thread>

namespace lekiwi {

namespace {

const std::map<std::string, RegSpec>& regTable() {
  static const std::map<std::string, RegSpec> tbl = {
      {"model_number", {3, 2, false, 15}},
      {"id", {5, 1, false, 7}},
      {"baud_rate", {6, 1, false, 7}},
      {"return_delay_time", {7, 1, false, 7}},
      {"min_position_limit", {9, 2, false, 15}},
      {"max_position_limit", {11, 2, false, 15}},
      {"phase", {18, 1, false, 7}},
      {"p_coefficient", {21, 1, false, 7}},
      {"d_coefficient", {22, 1, false, 7}},
      {"i_coefficient", {23, 1, false, 7}},
      {"homing_offset", {31, 2, true, 11}},
      {"operating_mode", {33, 1, false, 7}},
      {"torque_enable", {40, 1, false, 7}},
      {"acceleration", {41, 1, false, 7}},
      {"goal_position", {42, 2, true, 15}},
      {"goal_velocity", {46, 2, true, 15}},
      {"lock", {55, 1, false, 7}},
      {"present_position", {56, 2, true, 15}},
      {"present_velocity", {58, 2, true, 15}},
      {"present_voltage", {62, 1, false, 7}},
      {"present_temperature", {63, 1, false, 7}},
      {"present_current", {69, 2, false, 15}},
      {"maximum_acceleration", {85, 1, false, 7}},
  };
  return tbl;
}

std::string lowerStr(const std::string& s) {
  std::string out = s;
  std::transform(out.begin(), out.end(), out.begin(), [](unsigned char c) { return std::tolower(c); });
  return out;
}

void appendLeBytes(std::vector<uint8_t>& out, uint64_t val, int size) {
  for (int i = 0; i < size; ++i) out.push_back(static_cast<uint8_t>((val >> (8 * i)) & 0xFF));
}

uint64_t readLeBytes(const std::vector<uint8_t>& v, size_t pos, int size) {
  uint64_t val = 0;
  for (int i = 0; i < size; ++i) val |= (static_cast<uint64_t>(v[pos + i]) << (8 * i));
  return val;
}

}  // namespace

const RegSpec* findReg(const std::string& reg_name) {
  const auto& t = regTable();
  auto it = t.find(lowerStr(reg_name));
  return it == t.end() ? nullptr : &it->second;
}

int64_t decodeRegValue(uint64_t raw, const RegSpec& spec) {
  if (spec.sign_mag) {
    uint64_t sign_mask = static_cast<uint64_t>(1ULL << spec.sign_bit);
    uint64_t mag_mask = sign_mask - 1;
    uint64_t mag = raw & mag_mask;
    return (raw & sign_mask) ? -static_cast<int64_t>(mag) : static_cast<int64_t>(mag);
  }
  uint64_t mask = (spec.size >= 4) ? 0xFFFFFFFFULL : ((1ULL << (spec.size * 8)) - 1);
  return static_cast<int64_t>(raw & mask);
}

uint64_t encodeRegValue(int64_t value, const RegSpec& spec) {
  uint64_t bits = 0;
  if (spec.sign_mag) {
    uint64_t sign_mask = static_cast<uint64_t>(1ULL << spec.sign_bit);
    uint64_t mag_mask = sign_mask - 1;
    if (value < 0) {
      uint64_t mag = static_cast<uint64_t>(-value) & mag_mask;
      bits = sign_mask | mag;
    } else {
      bits = static_cast<uint64_t>(value) & mag_mask;
    }
  } else {
    bits = static_cast<uint64_t>(value);
  }
  uint64_t mask = (spec.size >= 4) ? 0xFFFFFFFFULL : ((1ULL << (spec.size * 8)) - 1);
  return bits & mask;
}

uint8_t feetechChecksum(uint8_t id, uint8_t length, const uint8_t* body, size_t body_len) {
  uint32_t sum = static_cast<uint32_t>(id) + static_cast<uint32_t>(length);
  for (size_t i = 0; i < body_len; ++i) sum += body[i];
  return static_cast<uint8_t>((~sum) & 0xFF);
}

std::vector<uint8_t> buildInstructionPacket(uint8_t id, uint8_t instr, const std::vector<uint8_t>& params) {
  uint8_t length = static_cast<uint8_t>(params.size() + 2);
  std::vector<uint8_t> out;
  out.reserve(params.size() + 6);
  out.push_back(0xFF);
  out.push_back(0xFF);
  out.push_back(id);
  out.push_back(length);
  out.push_back(instr);
  out.insert(out.end(), params.begin(), params.end());
  uint8_t chk = feetechChecksum(id, length, out.data() + 4, 1 + params.size());
  out.push_back(chk);
  return out;
}

SerialFeetechBus::SerialFeetechBus(int timeout_ms) : default_timeout_ms_(timeout_ms) {}
SerialFeetechBus::~SerialFeetechBus() { close(true); }

bool SerialFeetechBus::open(const std::string& port, std::string& err) {
  close(false);
  if (!serial_.open(port, 1000000, err)) return false;
  rx_.clear();
  std::this_thread::sleep_for(std::chrono::milliseconds(150));  // USB-CDC settle

  for (int id = 1; id <= 9; ++id) {
    int64_t model = 0;
    if (!readReg(id, "model_number", 4, model, err) || model != 777) {
      if (err.find("未返回 STS3215") == std::string::npos) {
        err = "握手失败：ID " + std::to_string(id) + " 未返回 STS3215 型号 777 (" + err + ")";
      }
      close(false);
      return false;
    }
  }
  return true;
}

void SerialFeetechBus::close(bool disable_torque) {
  if (serial_.isOpen() && disable_torque) {
    std::string ignored;
    for (int id = 1; id <= 9; ++id) writeReg(id, "torque_enable", 0, 1, ignored);
  }
  serial_.close();
  rx_.clear();
}

bool SerialFeetechBus::readStatusPacket(int timeout_ms, int expected_id,
                                        std::vector<uint8_t>& params, uint8_t& err_byte, int& out_id) {
  auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  uint8_t buf[128];

  while (true) {
    while (rx_.size() >= 4) {
      if (rx_[0] != 0xFF || rx_[1] != 0xFF) {
        rx_.pop_front();
        continue;
      }
      uint8_t id = rx_[2];
      uint8_t len = rx_[3];
      if (len < 2 || len > 32) {
        rx_.pop_front();
        continue;
      }
      size_t total = 4 + static_cast<size_t>(len);
      if (rx_.size() < total) break;
      std::vector<uint8_t> frame(rx_.begin(), rx_.begin() + static_cast<long>(total));
      for (size_t i = 0; i < total; ++i) rx_.pop_front();

      uint8_t body_for_chk[32];
      size_t blen = static_cast<size_t>(len) - 1;  // bytes from err through last param
      for (size_t i = 0; i < blen; ++i) body_for_chk[i] = frame[4 + i];
      uint8_t calc = feetechChecksum(frame[2], frame[3], body_for_chk, blen);
      uint8_t recv_chk = frame[4 + len - 1];
      if (calc != recv_chk) continue;  // Corrupt frame; keep scanning.

      if (expected_id >= 0 && static_cast<int>(id) != expected_id) continue;  // Wrong motor's packet.

      err_byte = frame[4];
      params.clear();
      for (int i = 0; i < len - 2; ++i) params.push_back(frame[5 + i]);
      out_id = id;
      return true;
    }

    auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      serial_.flushRx();
      rx_.clear();
      return false;
    }
    int remain_ms = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
    if (remain_ms <= 0) remain_ms = 1;
    int n = serial_.readSome(buf, sizeof(buf), remain_ms);
    if (n < 0) {
      serial_.flushRx();
      rx_.clear();
      return false;
    }
    for (int i = 0; i < n; ++i) rx_.push_back(buf[i]);
  }
}

bool SerialFeetechBus::writeReg(int id, const std::string& reg, int64_t value, int num_retry, std::string& err) {
  const RegSpec* spec = findReg(reg);
  if (!spec) {
    err = "未知寄存器: " + reg;
    return false;
  }
  std::vector<uint8_t> params{static_cast<uint8_t>(spec->addr)};
  appendLeBytes(params, encodeRegValue(value, *spec), spec->size);
  auto pkt = buildInstructionPacket(static_cast<uint8_t>(id), 0x03, params);

  std::string write_err;
  for (int attempt = 0; attempt <= num_retry; ++attempt) {
    serial_.flushRx();
    rx_.clear();
    if (serial_.writeAll(pkt.data(), pkt.size(), write_err)) {
      std::vector<uint8_t> sp;
      uint8_t se = 0;
      int rid = -1;
      if (readStatusPacket(default_timeout_ms_, id, sp, se, rid) && se == 0) {
        return true;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  err = "写入超时或拒绝: ID " + std::to_string(id) + " " + reg;
  return false;
}

bool SerialFeetechBus::readReg(int id, const std::string& reg, int num_retry, int64_t& out, std::string& err) {
  const RegSpec* spec = findReg(reg);
  if (!spec) {
    err = "未知寄存器: " + reg;
    return false;
  }
  std::vector<uint8_t> params{static_cast<uint8_t>(spec->addr), static_cast<uint8_t>(spec->size)};
  auto pkt = buildInstructionPacket(static_cast<uint8_t>(id), 0x02, params);

  std::string write_err;
  for (int attempt = 0; attempt <= num_retry; ++attempt) {
    serial_.flushRx();
    rx_.clear();
    if (serial_.writeAll(pkt.data(), pkt.size(), write_err)) {
      std::vector<uint8_t> sp;
      uint8_t se = 0;
      int rid = -1;
      if (readStatusPacket(default_timeout_ms_, id, sp, se, rid) && se == 0 &&
          static_cast<int>(sp.size()) >= spec->size) {
        out = decodeRegValue(readLeBytes(sp, 0, spec->size), *spec);
        return true;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  err = "读取超时或拒绝: ID " + std::to_string(id) + " " + reg;
  return false;
}

bool SerialFeetechBus::syncWriteReg(const std::string& reg, const std::vector<int>& ids,
                                    const std::vector<int64_t>& values, std::string& err) {
  const RegSpec* spec = findReg(reg);
  if (!spec) {
    err = "未知寄存器: " + reg;
    return false;
  }
  if (ids.size() != values.size() || ids.empty()) {
    err = "syncWrite 参数数量不匹配";
    return false;
  }
  std::vector<uint8_t> params{static_cast<uint8_t>(spec->addr), static_cast<uint8_t>(spec->size)};
  for (size_t i = 0; i < ids.size(); ++i) {
    params.push_back(static_cast<uint8_t>(ids[i]));
    appendLeBytes(params, encodeRegValue(values[i], *spec), spec->size);
  }
  auto pkt = buildInstructionPacket(0xFE, 0x83, params);
  return serial_.writeAll(pkt.data(), pkt.size(), err);
}

bool SerialFeetechBus::syncReadReg(const std::string& reg, const std::vector<int>& ids,
                                   std::vector<int64_t>& out, int num_retry, std::string& err) {
  const RegSpec* spec = findReg(reg);
  if (!spec) {
    err = "未知寄存器: " + reg;
    return false;
  }
  if (ids.empty()) {
    err = "syncRead 电机列表为空";
    return false;
  }
  std::vector<uint8_t> params{static_cast<uint8_t>(spec->addr), static_cast<uint8_t>(spec->size)};
  for (int id : ids) params.push_back(static_cast<uint8_t>(id));
  auto pkt = buildInstructionPacket(0xFE, 0x82, params);

  for (int attempt = 0; attempt <= num_retry; ++attempt) {
    serial_.flushRx();
    rx_.clear();
    if (serial_.writeAll(pkt.data(), pkt.size(), err)) {
      std::map<int, int64_t> by_id;
      std::set<int> remaining(ids.begin(), ids.end());
      auto deadline = std::chrono::steady_clock::now() +
                      std::chrono::milliseconds(default_timeout_ms_ + static_cast<int>(ids.size()) * 4);
      while (!remaining.empty()) {
        int rem = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count());
        if (rem <= 0) break;
        std::vector<uint8_t> sp;
        uint8_t se = 0;
        int rid = -1;
        if (!readStatusPacket(rem, -1, sp, se, rid)) break;
        auto it = remaining.find(rid);
        if (it != remaining.end()) {
          if (se == 0 && static_cast<int>(sp.size()) >= spec->size) {
            by_id[rid] = decodeRegValue(readLeBytes(sp, 0, spec->size), *spec);
            remaining.erase(it);
          }
        }
      }
      if (remaining.empty()) {
        out.clear();
        for (int id : ids) out.push_back(by_id[id]);
        return true;
      }
    }
    serial_.flushRx();
    rx_.clear();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  err = "同步读取失败: " + reg;
  return false;
}

}  // namespace lekiwi
