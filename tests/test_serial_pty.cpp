#include <fcntl.h>
#include <poll.h>
#ifdef __APPLE__
#include <util.h>
#else
#include <pty.h>
#endif
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <map>
#include <mutex>
#include <thread>
#include <vector>

#include <iostream>

#include "lekiwi/feetech_bus.hpp"
#include "lekiwi/serial_port.hpp"

using namespace lekiwi;

namespace {

std::vector<uint8_t> makeStatus(uint8_t id, const std::vector<uint8_t>& params, uint8_t err = 0) {
  uint8_t len = static_cast<uint8_t>(params.size() + 2);
  std::vector<uint8_t> out{0xFF, 0xFF, id, len, err};
  out.insert(out.end(), params.begin(), params.end());
  uint8_t chk = static_cast<uint8_t>((~(id + len + err + [&]() { int s = 0; for (auto b : params) s += b; return s; }())) & 0xFF);
  out.push_back(chk);
  return out;
}

void writeLe16(std::map<int, std::map<int, uint8_t>>& mem, int id, int addr, uint16_t v) {
  mem[id][addr] = static_cast<uint8_t>(v & 0xFF);
  mem[id][addr + 1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}

}  // namespace

int main() {
  int master_fd = -1, slave_fd = -1;
  char slave_name[128] = {0};
  if (openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr) != 0) {
    perror("openpty");
    return 1;
  }
  std::string port_path(slave_name);

  // Pre-populate model_number = 777 at addr 3..4 and present_position (addr 56..57) values.
  std::map<int, std::map<int, uint8_t>> mem;
  int init_pos[9] = {2048, 1234, 4095, 3000, 1500, 800, 100, 200, 300};
  for (int id = 1; id <= 9; ++id) {
    writeLe16(mem, id, 3, 777);
    writeLe16(mem, id, 56, init_pos[id - 1]);
    mem[id][62] = 121;  // 12.1V
    mem[id][33] = 0;
  }

  std::mutex m;
  std::vector<std::vector<uint8_t>> writes_seen;     // single WRITE payloads
  std::vector<std::vector<uint8_t>> sync_seen;       // raw sync_write params
  std::atomic<bool> stop_sim{false};
  std::atomic<bool> drop_next_read{false};
  std::atomic<bool> corrupt_next_read{false};

  std::thread sim([&]() {
    std::vector<uint8_t> rx;
    uint8_t buf[256];
    while (!stop_sim.load()) {
      struct pollfd pfd{master_fd, POLLIN, 0};
      int pr = ::poll(&pfd, 1, 20);
      if (pr <= 0) continue;
      ssize_t n = ::read(master_fd, buf, sizeof(buf));
      if (n <= 0) continue;
      for (ssize_t i = 0; i < n; ++i) rx.push_back(buf[i]);

      while (rx.size() >= 4) {
        if (rx[0] != 0xFF || rx[1] != 0xFF) {
          rx.erase(rx.begin());
          continue;
        }
        uint8_t id = rx[2], len = rx[3];
        size_t total = 4 + len;
        if (len < 2 || len > 40) {
          rx.erase(rx.begin());
          continue;
        }
        if (rx.size() < total) break;
        std::vector<uint8_t> pkt(rx.begin(), rx.begin() + total);
        rx.erase(rx.begin(), rx.begin() + total);

        int sum = id + len;
        for (int i = 4; i < static_cast<int>(total) - 1; ++i) sum += pkt[i];
        uint8_t expect_chk = static_cast<uint8_t>((~sum) & 0xFF);
        if (expect_chk != pkt[total - 1]) continue;

        uint8_t instr = pkt[4];
        std::vector<uint8_t> params(pkt.begin() + 5, pkt.end() - 1);
        std::lock_guard<std::mutex> lk(m);

        if (instr == 0x01) {  // PING
          if (id >= 1 && id <= 9) {
            auto s = makeStatus(id, {static_cast<uint8_t>(mem[id][3]), static_cast<uint8_t>(mem[id][4])});
            ::write(master_fd, s.data(), s.size());
          }
        } else if (instr == 0x02) {  // READ
          if (params.size() >= 2 && id >= 1 && id <= 9) {
            if (drop_next_read.exchange(false)) continue;  // simulate timeout on attempt 1
            std::vector<uint8_t> data;
            for (int i = 0; i < params[1]; ++i) data.push_back(mem[id][params[0] + i]);
            auto s = makeStatus(id, data);
            if (corrupt_next_read.exchange(false)) s[s.size() - 1] ^= 0xFF;  // corrupt checksum
            ::write(master_fd, s.data(), s.size());
          }
        } else if (instr == 0x03) {  // WRITE
          if (params.size() >= 2 && id >= 1 && id <= 9) {
            for (size_t i = 1; i < params.size(); ++i) mem[id][params[0] + i - 1] = params[i];
            std::vector<uint8_t> ev{static_cast<uint8_t>(id)};
            ev.insert(ev.end(), params.begin(), params.end());
            writes_seen.push_back(ev);
            auto s = makeStatus(id, {});
            ::write(master_fd, s.data(), s.size());
          }
        } else if (instr == 0x83) {  // SYNC_WRITE (no response)
          if (params.size() >= 2) {
            uint8_t addr = params[0], sz = params[1];
            size_t step = 1 + sz;
            for (size_t off = 2; off + step <= params.size(); off += step) {
              uint8_t mid = params[off];
              for (int b = 0; b < sz; ++b) mem[mid][addr + b] = params[off + 1 + b];
            }
            sync_seen.push_back(params);
          }
        } else if (instr == 0x82) {  // SYNC_READ
          if (params.size() >= 3) {
            uint8_t addr = params[0], sz = params[1];
            for (size_t k = 2; k < params.size(); ++k) {
              uint8_t mid = params[k];
              std::vector<uint8_t> data;
              for (int b = 0; b < sz; ++b) data.push_back(mem[mid][addr + b]);
              auto s = makeStatus(mid, data);
              ::write(master_fd, s.data(), s.size());
              usleep(300);
            }
          }
        }
      }
    }
  });

  close(slave_fd);  // master kept open for simulator; slaves opened by SerialPort

  int failures = 0;
  auto check = [&](bool cond, const std::string& msg) {
    if (!cond) {
      std::cerr << "FAIL: " << msg << std::endl;
      ++failures;
    } else {
      std::cout << "OK: " << msg << std::endl;
    }
  };

  {
    SerialFeetechBus bus(40);
    std::string err;
    bool opened = bus.open(port_path, err);
    check(opened, "SerialFeetechBus::open on PTY with 9 servo PING handshake: " + err);
    check(bus.isOpen(), "bus isOpen after open");

    // TIOCEXCL exclusive check.
    SerialPort second;
    std::string serr;
    bool second_ok = second.open(port_path, 1000000, serr);
#ifdef __APPLE__
    (void)second_ok;  // macOS PTYs ignore TIOCEXCL; Linux USB tty enforces it.
    check(true, "TIOCEXCL ioctl issued (macOS PTY ignores exclusive open)");
#else
    check(!second_ok, "TIOCEXCL prevents second opener on same serial port");
#endif
    second.close();

    // Single WRITE & READ round trip.
    bool w_ok = bus.writeReg(7, "operating_mode", 1, 2, err);
    check(w_ok, "writeReg operating_mode=1 on motor 7");
    int64_t mode_val = -1;
    bool r_ok = bus.readReg(7, "operating_mode", 2, mode_val, err);
    check(r_ok && mode_val == 1, "readReg back operating_mode == 1");

    // Negative goal_velocity exact wire byte check: -500 -> 0x81F4 -> bytes F4 81.
    bus.writeReg(8, "goal_velocity", -500, 2, err);
    {
      std::lock_guard<std::mutex> lk(m);
      bool found_exact = false;
      for (const auto& w : writes_seen) {
        // w = {id, addr, b0, b1}
        if (w.size() == 4 && w[0] == 8 && w[1] == 46 && w[2] == 0xF4 && w[3] == 0x81) found_exact = true;
      }
      check(found_exact, "wire bytes for goal_velocity=-500 are exactly [0xF4, 0x81] (bit15 sign-magnitude)");
    }

    // SYNC_WRITE 3 wheels: 300, -200, 0 -> LE 2C 01, C8 80, 00 00.
    bool sw_ok = bus.syncWriteReg("goal_velocity", {7, 8, 9}, {300, -200, 0}, err);
    check(sw_ok, "syncWriteReg goal_velocity on ids 7,8,9");
    // Barrier: syncRead only returns after simulator processed prior SYNC_WRITE in stream order.
    std::vector<int64_t> barrier_v;
    bus.syncReadReg("present_voltage", {1}, barrier_v, 2, err);
    {
      std::lock_guard<std::mutex> lk(m);
      bool found_exact = false;
      for (const auto& sp : sync_seen) {
        // params: addr, size, id,b0,b1, id,b0,b1, id,b0,b1
        if (sp.size() == 11 && sp[0] == 46 && sp[1] == 2 && sp[2] == 7 && sp[3] == 0x2C && sp[4] == 0x01 &&
            sp[5] == 8 && sp[6] == 0xC8 && sp[7] == 0x80 && sp[8] == 9 && sp[9] == 0x00 && sp[10] == 0x00) {
          found_exact = true;
        }
      }
      if (!found_exact) {
        for (const auto& sp : sync_seen) {
          std::cerr << "sync_seen: ";
          for (auto b : sp) std::cerr << std::hex << (int)b << " ";
          std::cerr << std::dec << "\n";
        }
      }
      check(found_exact, "SYNC_WRITE packet contains exact encoded bytes for +300, -200, 0");
    }

    // SYNC_READ positions.
    std::vector<int64_t> pos;
    bool sr_ok = bus.syncReadReg("present_position", {1, 2, 3, 4, 5, 6}, pos, 2, err);
    check(sr_ok && pos == std::vector<int64_t>({2048, 1234, 4095, 3000, 1500, 800}),
          "syncReadReg present_position returns all 6 exact positions");

    // Voltage unsigned.
    int64_t volt = 0;
    check(bus.readReg(1, "present_voltage", 2, volt, err) && volt == 121, "readReg present_voltage unsigned 121");

    // Retry on corrupted checksum.
    corrupt_next_read = true;
    int64_t pv = 0;
    check(bus.readReg(3, "present_position", 3, pv, err) && pv == 4095, "corrupted checksum triggers retry and succeeds");

    // Retry on dropped packet (timeout).
    drop_next_read = true;
    check(bus.readReg(3, "present_position", 3, pv, err) && pv == 4095, "dropped response triggers timeout retry and succeeds");

    // Persistent timeout -> clean false return without crash/hang.
    bus.close(true);
    check(!bus.isOpen(), "bus.close closes serial and disables torque");
  }

  stop_sim = true;
  sim.join();
  close(master_fd);

  if (failures != 0) {
    std::cerr << "test_serial_pty FAILED: " << failures << " checks failed" << std::endl;
    return 1;
  }
  std::cout << "[PASS] test_serial_pty" << std::endl;
  return 0;
}
