#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "lekiwi/feetech_bus.hpp"

namespace lekiwi {

class MockBus : public IBus {
 public:
  struct Event {
    std::string kind;  // "open", "close", "torque_on", "torque_off", "goal_pos", "goal_vel", "write"
    std::vector<int> ids;
    std::vector<int64_t> vals;
    std::chrono::steady_clock::time_point t = std::chrono::steady_clock::now();
  };

  std::mutex m;
  bool is_open = false;
  bool fail_open = false;
  bool hard_fail_reads = false;
  int drop_sync_reads = 0;
  bool simulate_follow = true;
  std::map<int, std::map<std::string, int64_t>> reg;
  std::vector<Event> events;

  MockBus() { resetRegs(); }

  void resetRegs() {
    reg.clear();
    for (int id = 1; id <= 9; ++id) {
      reg[id]["model_number"] = 777;
      reg[id]["min_position_limit"] = 0;
      reg[id]["max_position_limit"] = 4095;
      reg[id]["present_position"] = (id <= 5) ? (1800 + id * 40) : 1800;
      if (id == 6) reg[id]["present_position"] = 1700;
      reg[id]["present_velocity"] = 0;
      reg[id]["present_voltage"] = 120;
      reg[id]["operating_mode"] = (id <= 6) ? 0 : 1;
      reg[id]["phase"] = 0;
      reg[id]["torque_enable"] = 0;
      reg[id]["lock"] = 1;
    }
  }

  bool open(const std::string& port, std::string& err) override {
    std::lock_guard<std::mutex> lk(m);
    if (fail_open) {
      err = "mock open failed";
      return false;
    }
    is_open = true;
    events.push_back({"open", {}, {}});
    return true;
  }

  void close(bool disable_torque = true) override {
    std::lock_guard<std::mutex> lk(m);
    if (disable_torque) {
      for (int id = 1; id <= 9; ++id) reg[id]["torque_enable"] = 0;
    }
    is_open = false;
    events.push_back({"close", {}, {}});
  }

  bool isOpen() const override {
    // isOpen is called by controller thread only; const_cast for mutex lock.
    std::lock_guard<std::mutex> lk(const_cast<std::mutex&>(m));
    return is_open;
  }

  bool writeReg(int id, const std::string& reg_name, int64_t value, int num_retry, std::string& err) override {
    std::lock_guard<std::mutex> lk(m);
    reg[id][reg_name] = value;
    if (reg_name == "torque_enable") {
      events.push_back({value ? "torque_on" : "torque_off", {id}, {value}});
    } else if (reg_name != "lock") {
      events.push_back({"write:" + reg_name, {id}, {value}});
    }
    if (!is_open) {
      err = "mock not open";
      return false;
    }
    if (reg_name == "goal_position") {
      sim_goal[id] = value;
      if (simulate_follow) reg[id]["present_position"] = value;
    }
    return true;
  }

  bool readReg(int id, const std::string& reg_name, int num_retry, int64_t& out, std::string& err) override {
    std::lock_guard<std::mutex> lk(m);
    if (hard_fail_reads || !is_open) {
      err = "mock read fail";
      return false;
    }
    out = reg[id][reg_name];
    return true;
  }

  bool syncWriteReg(const std::string& reg_name, const std::vector<int>& ids,
                    const std::vector<int64_t>& values, std::string& err) override {
    std::lock_guard<std::mutex> lk(m);
    if (!is_open) {
      err = "mock not open";
      return false;
    }
    for (size_t i = 0; i < ids.size(); ++i) {
      reg[ids[i]][reg_name] = values[i];
      if (reg_name == "goal_position") {
        sim_goal[ids[i]] = values[i];
        if (!simulate_follow) reg[ids[i]]["present_position"] = values[i];
      } else if (reg_name == "goal_velocity") {
        reg[ids[i]]["present_velocity"] = values[i];
      }
    }
    if (reg_name == "goal_position") {
      events.push_back({"goal_pos", ids, values});
      // Bound memory growth on long runs.
      if (events.size() > 40000) events.erase(events.begin(), events.begin() + 5000);
    } else if (reg_name == "goal_velocity") {
      events.push_back({"goal_vel", ids, values});
    }
    return true;
  }

  bool syncReadReg(const std::string& reg_name, const std::vector<int>& ids,
                   std::vector<int64_t>& out, int num_retry, std::string& err) override {
    std::lock_guard<std::mutex> lk(m);
    if (hard_fail_reads || drop_sync_reads > 0 || !is_open) {
      if (drop_sync_reads > 0) --drop_sync_reads;
      err = "mock sync read fail: " + reg_name;
      return false;
    }
    out.clear();
    for (int id : ids) {
      // Simulate physical lag when follow mode with lag is desired.
      if (reg_name == "present_position" && simulate_follow && sim_goal.count(id)) {
        // Gentle tracking for smooth lag (30% per read interval).
        double cur = static_cast<double>(reg[id]["present_position"]);
        double tgt = static_cast<double>(sim_goal[id]);
        double nxt = cur + 0.5 * (tgt - cur);
        reg[id]["present_position"] = static_cast<int64_t>(std::lround(nxt));
      }
      if (reg_name == "present_velocity" && reg[7]["operating_mode"] == 1 && sim_goal.count(id)) {
        // For wheels, goal_velocity stored in reg[id]["goal_velocity"].
      }
      out.push_back(reg[id][reg_name]);
    }
    return true;
  }

  void setPos(int id, int64_t raw) {
    std::lock_guard<std::mutex> lk(m);
    reg[id]["present_position"] = raw;
    sim_goal[id] = raw;
  }

  int64_t getReg(int id, const std::string& name) {
    std::lock_guard<std::mutex> lk(m);
    return reg[id][name];
  }

 private:
  std::map<int, int64_t> sim_goal;
};

}  // namespace lekiwi
