#include "lekiwi/controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>

#include "lekiwi/calibration.hpp"

namespace lekiwi {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTolIk = 0.015;

double roundTo(double v, int digits) {
  double p = 1.0;
  for (int i = 0; i < digits; ++i) p *= 10.0;
  double r = std::nearbyint(v * p) / p;
  return r == 0.0 ? 0.0 : r;
}

double clampd(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }

std::vector<int> armIds() {
  std::vector<int> ids;
  for (int i = 1; i <= 6; ++i) ids.push_back(i);
  return ids;
}

std::vector<int> baseIds() { return {7, 8, 9}; }

std::vector<int> allIds() {
  std::vector<int> ids;
  for (int i = 1; i <= 9; ++i) ids.push_back(i);
  return ids;
}

}  // namespace

Controller::Controller(std::unique_ptr<IBus> bus, std::string port, std::string config_dir)
    : bus_(std::move(bus)), port_(std::move(port)), config_dir_(std::move(config_dir)) {
  calib_file_ = config_dir_ + "/urdf_calibration.json";
  last_good_comm_ = std::chrono::steady_clock::now();
}

Controller::~Controller() { stop(); }

void Controller::start() {
  bool expected = false;
  if (!started_.compare_exchange_strong(expected, true)) return;
  thread_ = std::thread(&Controller::threadMain, this);
}

void Controller::stop() {
  if (!started_.load()) return;
  stop_requested_.store(true);
  task_cv_.notify_all();
  if (thread_.joinable()) thread_.join();
}

nlohmann::json Controller::handleCommand(nlohmann::json cmd, int timeout_ms) {
  if (!started_.load()) start();
  auto id = cmd.value("id", std::string(""));
  auto promise = std::make_shared<std::promise<nlohmann::json>>();
  std::future<nlohmann::json> fut = promise->get_future();
  {
    std::lock_guard<std::mutex> lk(task_m_);
    tasks_.push_back(Task{std::move(cmd), promise});
  }
  task_cv_.notify_one();

  if (fut.wait_for(std::chrono::milliseconds(timeout_ms)) != std::future_status::ready) {
    nlohmann::json r = {{"type", "reply"}, {"id", id}, {"ok", false}, {"error", "命令执行超时"}};
    return r;
  }
  nlohmann::json res = fut.get();
  res["type"] = "reply";
  res["id"] = id;
  if (!res.contains("ok")) res["ok"] = true;
  return res;
}

std::string Controller::latestStateJson() {
  std::lock_guard<std::mutex> lk(state_m_);
  if (latest_state_json_.empty()) {
    nlohmann::json s = {{"type", "state"}, {"connected", false}, {"connecting", false}};
    return s.dump();
  }
  return latest_state_json_;
}

int Controller::addListener(std::function<void(const std::string&)> cb) {
  std::lock_guard<std::mutex> lk(listen_m_);
  int id = next_listener_id_++;
  listeners_[id] = std::move(cb);
  return id;
}

void Controller::removeListener(int id) {
  std::lock_guard<std::mutex> lk(listen_m_);
  listeners_.erase(id);
}

void Controller::threadMain() {
  last_tick_ = std::chrono::steady_clock::now();
  last_base_cmd_time_ = last_tick_;
  last_volt_time_ = last_tick_;
  last_telem_time_ = last_tick_;
  last_good_comm_ = last_tick_;

  // Initial auto-connect attempt (errors are surfaced in state JSON).
  try {
    connect();
  } catch (const std::exception& e) {
    std::cerr << "[lekiwi] auto-connect failed: " << e.what() << std::endl;
  }

  const auto period = std::chrono::nanoseconds(33333333);  // 30 Hz
  auto next_tick = std::chrono::steady_clock::now() + period;

  while (!stop_requested_.load()) {
    processTasks();

    auto now = std::chrono::steady_clock::now();
    if (now >= next_tick) {
      double dt = std::chrono::duration<double>(now - last_tick_).count();
      last_tick_ = now;
      if (dt <= 0.0) dt = 1.0 / 30.0;
      dt = std::min(dt, 0.1);
      tick(dt);
      next_tick += period;
      auto after = std::chrono::steady_clock::now();
      if (next_tick < after || next_tick - after > std::chrono::milliseconds(100)) {
        next_tick = after + period;
      }
    }

    std::unique_lock<std::mutex> lk(task_m_);
    task_cv_.wait_until(lk, next_tick, [this] { return stop_requested_.load() || !tasks_.empty(); });
  }

  cleanupHardware();
  if (!cleanup_done_.exchange(true)) {
    // Final cleanup already done above; emit offline state once.
    connected_ = false;
    emitState();
  }
}

void Controller::processTasks() {
  for (;;) {
    Task t;
    {
      std::lock_guard<std::mutex> lk(task_m_);
      if (tasks_.empty()) return;
      t = std::move(tasks_.front());
      tasks_.pop_front();
    }
    nlohmann::json out;
    try {
      out = dispatch(t.cmd);
      emitState();
    } catch (const std::exception& e) {
      out = {{"ok", false}, {"error", e.what()}};
      emitState();
    } catch (...) {
      out = {{"ok", false}, {"error", "未知内部异常"}};
      emitState();
    }
    try {
      t.promise->set_value(std::move(out));
    } catch (...) {
    }
  }
}

void Controller::setTorque(const std::vector<int>& ids, bool enable, int num_retry) {
  writeAllTorque(ids, enable, num_retry);
}

void Controller::writeAllTorque(const std::vector<int>& ids, bool enable, int num_retry) {
  std::string first_err;
  for (int id : ids) {
    std::string err;
    bool ok = false;
    if (enable) {
      // Close EEPROM lock then enable torque.
      bus_->writeReg(id, "lock", 1, 2, err);
      ok = bus_->writeReg(id, "torque_enable", 1, num_retry, err);
    } else {
      ok = bus_->writeReg(id, "torque_enable", 0, num_retry, err);
      // Open EEPROM lock while torque is off.
      std::string lerr;
      bus_->writeReg(id, "lock", 0, 2, lerr);
    }
    if (!ok && first_err.empty()) first_err = err;
  }
  if (!first_err.empty()) throw std::runtime_error(first_err);
}

bool Controller::syncWriteRetry(const std::string& reg, const std::vector<int>& ids,
                                const std::vector<int64_t>& vals, int num_retry) {
  std::string err;
  for (int i = 0; i <= num_retry; ++i) {
    if (bus_->syncWriteReg(reg, ids, vals, err)) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return false;
}

void Controller::syncReadArm6(std::array<double, kArmCount>& out, int num_retry) {
  std::vector<int64_t> vals;
  std::string err;
  if (!bus_->syncReadReg("present_position", armIds(), vals, num_retry, err)) {
    throw std::runtime_error(err);
  }
  for (int i = 0; i < kArmCount; ++i) {
    out[i] = static_cast<double>(vals[i]);
    pos_raw_meas_[i] = static_cast<int>(vals[i]);
  }
}

void Controller::configure() {
  writeAllTorque(allIds(), false, 3);

  std::vector<int64_t> hold;
  std::string err;
  if (!bus_->syncReadReg("present_position", armIds(), hold, 2, err)) {
    throw std::runtime_error("读取初始位置失败: " + err);
  }

  for (int id : armIds()) {
    if (!bus_->writeReg(id, "operating_mode", 0, 3, err)) throw std::runtime_error(err);
  }
  for (int id : baseIds()) {
    if (!bus_->writeReg(id, "operating_mode", 1, 3, err)) throw std::runtime_error(err);
  }

  // Preload Goal_Position before torque enable so arm never jumps to stale goals.
  if (!syncWriteRetry("goal_position", armIds(), hold, 5)) {
    throw std::runtime_error("预写目标位置失败");
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  // configure_motors()
  for (int id : allIds()) {
    bus_->writeReg(id, "return_delay_time", 0, 3, err);
    bus_->writeReg(id, "maximum_acceleration", 254, 3, err);
    bus_->writeReg(id, "acceleration", 254, 3, err);
    int64_t phase = 0;
    if (bus_->readReg(id, "phase", 3, phase, err) && (phase & 0x10)) {
      bus_->writeReg(id, "phase", phase & ~0x10LL, 3, err);
    }
  }
  for (int id : armIds()) {
    bus_->writeReg(id, "p_coefficient", 16, 3, err);
    bus_->writeReg(id, "i_coefficient", 0, 3, err);
    bus_->writeReg(id, "d_coefficient", 32, 3, err);
  }

  // Close lock and enable torque on all motors (official configure enables bus-wide torque).
  writeAllTorque(allIds(), true, 3);
}

void Controller::connect() {
  if (connected_) {
    emitState();
    return;
  }
  connecting_ = true;
  has_error_ = false;
  error_.clear();
  emitState();

  std::string last_err;
  for (int attempt = 0; attempt < 3; ++attempt) {
    std::string err;
    try {
      if (!bus_->open(port_, err)) throw std::runtime_error(err);
      try {
        configure();
      } catch (const std::exception&) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        writeAllTorque(allIds(), false, 2);
        configure();
      }

      std::vector<int64_t> pos, mins, maxs;
      if (!bus_->syncReadReg("present_position", armIds(), pos, 4, err)) throw std::runtime_error(err);
      if (!bus_->syncReadReg("min_position_limit", armIds(), mins, 3, err)) throw std::runtime_error(err);
      if (!bus_->syncReadReg("max_position_limit", armIds(), maxs, 3, err)) throw std::runtime_error(err);

      ArmArr pos_arr{};
      for (int i = 0; i < kArmCount; ++i) {
        pos_arr[i] = static_cast<double>(pos[i]);
        pos_raw_meas_[i] = static_cast<int>(pos[i]);
        hw_min_[i] = static_cast<int>(mins[i]);
        hw_max_[i] = static_cast<int>(maxs[i]);
      }
      arm_torque_ = true;
      estop_ = false;
      base_target_ = {0, 0, 0};
      base_cur_ = {0, 0, 0};
      reanchor(pos_arr);
      loadOrEstimateZero();
      recomputeIkBounds();
      ik_active_ = false;
      ik_q_ = kin_.rawToQ({pos_arr[0], pos_arr[1], pos_arr[2], pos_arr[3], pos_arr[4]});
      ik_q_valid_ = true;
      last_good_comm_ = std::chrono::steady_clock::now();
      {
        std::vector<int64_t> vv;
        std::string verr;
        if (bus_->syncReadReg("present_voltage", {1}, vv, 2, verr) && !vv.empty()) {
          voltage_ = roundTo(static_cast<double>(vv[0]) / 10.0, 1);
        }
      }
      last_volt_time_ = std::chrono::steady_clock::now();
      connected_ = true;
      has_error_ = false;
      error_.clear();
      connecting_ = false;
      emitState();
      return;
    } catch (const std::exception& e) {
      last_err = e.what();
      cleanupHardware();
      std::this_thread::sleep_for(std::chrono::milliseconds(300));
    }
  }

  connecting_ = false;
  if (last_err.find("busy") != std::string::npos || last_err.find("Device or resource busy") != std::string::npos ||
      last_err.find("无法打开") != std::string::npos) {
    has_error_ = true;
    error_ = "无法打开串口（可能被其他程序占用）：" + last_err;
  } else {
    has_error_ = true;
    error_ = "连接失败（已自动重试 3 次）：" + (last_err.empty() ? "未知错误" : last_err);
  }
  emitState();
  throw std::runtime_error(error_);
}

void Controller::cleanupHardware() {
  if (bus_->isOpen()) {
    syncWriteRetry("goal_velocity", baseIds(), {0, 0, 0}, 5);
    try {
      bus_->close(true);  // disables torque on all motors and closes serial fd
    } catch (...) {
    }
  }
  connected_ = false;
  arm_torque_ = false;
  ik_active_ = false;
  base_cur_ = {0, 0, 0};
  base_target_ = {0, 0, 0};
}

void Controller::disconnect() {
  cleanupHardware();
  emitState();
}

void Controller::loadOrEstimateZero() {
  std::array<int, 5> mn{}, mx{};
  for (int i = 0; i < 5; ++i) {
    mn[i] = hw_min_[i];
    mx[i] = hw_max_[i];
  }
  QArr est = ArmKinematics::estimateZeroRaw(mn, mx);
  QArr loaded{};
  if (loadZeroCalib(calib_file_, loaded)) {
    zero_urdf_raw_ = loaded;
    has_saved_calib_ = true;
  } else {
    zero_urdf_raw_ = est;
    has_saved_calib_ = false;
  }
  has_zero_urdf_ = true;
  kin_.setZeroRaw(zero_urdf_raw_);
}

void Controller::saveZeroCalib() {
  if (!::lekiwi::saveZeroCalib(calib_file_, zero_urdf_raw_)) {
    std::cerr << "[lekiwi] warning: failed to save calibration file " << calib_file_ << std::endl;
    return;
  }
  has_saved_calib_ = true;
}

void Controller::recomputeIkBounds() {
  auto mn = kin_.qMin();
  auto mx = kin_.qMax();
  auto raw_min = kin_.qToRaw(mn);
  auto raw_max = kin_.qToRaw(mx);
  for (int i = 0; i < 5; ++i) {
    double lo = std::max(8.0, raw_min[i]);
    double hi = std::min(4087.0, raw_max[i]);
    lo = std::min(lo, static_cast<double>(pos_raw_meas_[i]));
    hi = std::max(hi, static_cast<double>(pos_raw_meas_[i]));
    ik_lo_raw_[i] = lo;
    ik_hi_raw_[i] = hi;
  }
}

void Controller::computeBounds(int idx, double span_deg, double& lo, double& hi) const {
  double hw_lo = hw_min_[idx] + 4.0;
  double hw_hi = hw_max_[idx] - 4.0;
  double origin = origin_raw_[idx];
  lo = std::max(hw_lo, origin - span_deg * kTicksPerDeg);
  hi = std::min(hw_hi, origin + span_deg * kTicksPerDeg);
  lo = std::min(lo, origin);
  hi = std::max(hi, origin);
}

void Controller::reanchor(const ArmArr& pos) {
  for (int i = 0; i < 5; ++i) {
    origin_raw_[i] = pos[i];
    zero_raw_[i] = pos[i];
    target_raw_[i] = pos[i];
    cmd_raw_[i] = pos[i];
    computeBounds(i, kManualSpanDeg[i], lo_raw_[i], hi_raw_[i]);
  }
  double g_lo = hw_min_[5] + 8.0;
  double g_hi = hw_max_[5] - 8.0;
  double g_origin = std::min(g_hi, std::max(g_lo, pos[5]));
  origin_raw_[5] = g_origin;
  zero_raw_[5] = g_lo;
  target_raw_[5] = g_origin;
  cmd_raw_[5] = g_origin;
  lo_raw_[5] = g_lo;
  hi_raw_[5] = g_hi;
}

void Controller::setArmTorque(bool enable) {
  if (!connected_ || !bus_->isOpen()) throw std::runtime_error("机器人未连接");
  if (enable) {
    std::array<double, kArmCount> pos{};
    syncReadArm6(pos, 2);
    for (int i = 0; i < kArmCount; ++i) {
      cmd_raw_[i] = pos[i];
      target_raw_[i] = pos[i];
    }
    std::vector<int64_t> goals(6);
    for (int i = 0; i < kArmCount; ++i) goals[i] = static_cast<int64_t>(std::nearbyint(target_raw_[i]));
    if (!syncWriteRetry("goal_position", armIds(), goals, 5)) {
      throw std::runtime_error("预写保持位置失败");
    }
    writeAllTorque(armIds(), true, 3);
    arm_torque_ = true;
  } else {
    ik_active_ = false;
    writeAllTorque(armIds(), false, 3);
    arm_torque_ = false;
  }
}

void Controller::setEstop(bool active) {
  estop_ = active;
  if (active) ik_active_ = false;
  base_target_ = {0, 0, 0};
  base_cur_ = {0, 0, 0};
  if (connected_ && bus_->isOpen()) {
    syncWriteRetry("goal_velocity", baseIds(), {0, 0, 0}, 5);
    if (active) {
      std::array<double, kArmCount> pos{};
      syncReadArm6(pos, 2);
      for (int i = 0; i < kArmCount; ++i) {
        target_raw_[i] = pos[i];
        cmd_raw_[i] = pos[i];
      }
    }
  }
}

BaseIntArr Controller::bodyToWheelRaw(double x, double y, double theta_deg) const {
  double theta_rad = theta_deg * (kPi / 180.0);
  const double angles[3] = {(240.0 - 90.0) * kPi / 180.0, (0.0 - 90.0) * kPi / 180.0, (120.0 - 90.0) * kPi / 180.0};
  const double base_radius = 0.125, wheel_radius = 0.05, max_raw = 3000.0;
  double degs[3], max_abs = 0.0;
  for (int i = 0; i < 3; ++i) {
    double lin = std::cos(angles[i]) * x + std::sin(angles[i]) * y + base_radius * theta_rad;
    double radps = lin / wheel_radius;
    degs[i] = radps * (180.0 / kPi);
    max_abs = std::max(max_abs, std::abs(degs[i] * kTicksPerDeg));
  }
  double scale = max_abs > max_raw ? max_raw / max_abs : 1.0;
  BaseIntArr out{};
  for (int i = 0; i < 3; ++i) {
    long v = std::lround(degs[i] * scale * kTicksPerDeg);
    v = std::max(-0x7FFFL, std::min(0x7FFFL, v));
    out[i] = static_cast<int>(v);
  }
  return out;
}

std::array<double, 3> Controller::wheelRawToBody(int l, int b, int r) const {
  const double base_radius = 0.125, wheel_radius = 0.05;
  const double angles[3] = {(240.0 - 90.0) * kPi / 180.0, (0.0 - 90.0) * kPi / 180.0, (120.0 - 90.0) * kPi / 180.0};
  double raw[3] = {static_cast<double>(l), static_cast<double>(b), static_cast<double>(r)};
  double v[3];  // linear wheel speeds
  for (int i = 0; i < 3; ++i) v[i] = (raw[i] / kTicksPerDeg * kPi / 180.0) * wheel_radius;

  // 3x3 matrix M rows: [cos a_i, sin a_i, base_radius]; compute inverse analytically.
  double m[3][3];
  for (int i = 0; i < 3; ++i) {
    m[i][0] = std::cos(angles[i]);
    m[i][1] = std::sin(angles[i]);
    m[i][2] = base_radius;
  }
  double inv[3][3];
  double det =
      m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
      m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
      m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  inv[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) / det;
  inv[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) / det;
  inv[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) / det;
  inv[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) / det;
  inv[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) / det;
  inv[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) / det;
  inv[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) / det;
  inv[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) / det;
  inv[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) / det;

  double out[3] = {0, 0, 0};
  for (int r_i = 0; r_i < 3; ++r_i)
    for (int c_i = 0; c_i < 3; ++c_i) out[r_i] += inv[r_i][c_i] * v[c_i];
  return {out[0], out[1], out[2] * 180.0 / kPi};
}

nlohmann::json Controller::dispatch(const nlohmann::json& msg) {
  std::string cmd = msg.value("cmd", std::string(""));
  nlohmann::json result = {{"ok", true}};

  if (cmd == "connect") {
    connect();
  } else if (cmd == "disconnect") {
    disconnect();
  } else if (cmd == "status") {
    emitState();
  } else if (cmd == "base") {
    if (!connected_) throw std::runtime_error("机器人未连接");
    double x = clampd(msg.value("x", 0.0), -1.0, 1.0);
    double y = clampd(msg.value("y", 0.0), -1.0, 1.0);
    double th = clampd(msg.value("theta", 0.0), -1.0, 1.0);
    double mag = std::hypot(x, y);
    if (mag > 1.0) {
      x /= mag;
      y /= mag;
    }
    std::string sp = msg.value("speed", std::string(kProfiles[static_cast<int>(speed_level_)].name));
    speed_level_ = SpeedLevel::Low;
    for (const auto& p : kProfiles)
      if (sp == p.name) speed_level_ = p.level;
    if (!estop_) {
      base_target_ = {x, y, th};
      last_base_cmd_time_ = std::chrono::steady_clock::now();
    }
  } else if (cmd == "ik_mode") {
    bool enable = msg.value("enable", true);
    if (!enable) {
      ik_active_ = false;
      for (int i = 0; i < 5; ++i) target_raw_[i] = cmd_raw_[i];
      emitState();
    } else {
      if (!connected_ || estop_) throw std::runtime_error("机器人未连接或处于急停状态");
      if (!arm_torque_) setArmTorque(true);
      ArmArr pos{};
      syncReadArm6(pos, 2);
      QArr q_cur = kin_.rawToQ({pos[0], pos[1], pos[2], pos[3], pos[4]});
      auto t_cur = kin_.forward(q_cur);
      ee_goal_pos_ = {t_cur[3], t_cur[7], t_cur[11]};
      ee_start_pos_ = ee_goal_pos_;
      ee_goal_valid_ = true;
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) ee_rot_ref_[r * 3 + c] = t_cur[r * 4 + c];
      ik_q_ = q_cur;
      ik_q_valid_ = true;
      for (int i = 0; i < kArmCount; ++i) {
        cmd_raw_[i] = pos[i];
        target_raw_[i] = pos[i];
      }
      ik_active_ = true;
      emitState();
    }
  } else if (cmd == "ee_target") {
    if (!connected_ || !ik_active_ || !arm_torque_ || estop_) {
      throw std::runtime_error("末端拖拽未激活或机械臂力矩未开启");
    }
    if (!msg.contains("pos") || !msg["pos"].is_array() || msg["pos"].size() != 3) {
      throw std::runtime_error("ee_target.pos 必须是长度为 3 的数组");
    }
    const double lo[3] = {0.06, -0.26, -0.02};
    const double hi[3] = {0.45, 0.26, 0.36};
    for (int i = 0; i < 3; ++i) {
      ee_goal_pos_[i] = clampd(msg["pos"][i].get<double>(), lo[i], hi[i]);
    }
  } else if (cmd == "ee_home") {
    if (ik_active_ && ee_goal_valid_) ee_goal_pos_ = ee_start_pos_;
  } else if (cmd == "arm") {
    if (!connected_ || !arm_torque_ || estop_) throw std::runtime_error("机械臂力矩未开启或处于急停状态");
    ik_active_ = false;
    std::string name = msg.value("name", std::string(""));
    int idx = -1;
    for (int i = 0; i < 5; ++i)
      if (kArmNames[i] == name) idx = i;
    if (idx < 0) throw std::runtime_error("未知关节: " + name);
    double deg = msg.value("deg", 0.0);
    double raw = zero_raw_[idx] + deg * kTicksPerDeg;
    target_raw_[idx] = std::min(hi_raw_[idx], std::max(lo_raw_[idx], raw));
  } else if (cmd == "gripper") {
    if (!connected_ || !arm_torque_ || estop_) throw std::runtime_error("机械臂力矩未开启或处于急停状态");
    double pct = clampd(msg.value("value", 0.0), 0.0, 100.0);
    double lo = lo_raw_[5], hi = hi_raw_[5];
    target_raw_[5] = lo + (hi - lo) * (pct / 100.0);
  } else if (cmd == "arm_home") {
    if (!connected_ || estop_) throw std::runtime_error("机器人未连接或处于急停状态");
    ik_active_ = false;
    for (int i = 0; i < kArmCount; ++i) target_raw_[i] = origin_raw_[i];
  } else if (cmd == "arm_zero") {
    if (!connected_ || estop_) throw std::runtime_error("机器人未连接或处于急停状态");
    ik_active_ = false;
    ArmArr pos{};
    syncReadArm6(pos, 2);
    reanchor(pos);
    if (arm_torque_) {
      std::vector<int64_t> goals(6);
      for (int i = 0; i < kArmCount; ++i) goals[i] = static_cast<int64_t>(std::nearbyint(target_raw_[i]));
      syncWriteRetry("goal_position", armIds(), goals, 5);
    }
  } else if (cmd == "calib_enter") {
    if (!connected_) throw std::runtime_error("机器人未连接");
    ik_active_ = false;
    base_target_ = {0, 0, 0};
    base_cur_ = {0, 0, 0};
    syncWriteRetry("goal_velocity", baseIds(), {0, 0, 0}, 5);
    if (arm_torque_) setArmTorque(false);
    ArmArr pos{};
    syncReadArm6(pos, 3);
    for (int i = 0; i < kArmCount; ++i) {
      cmd_raw_[i] = pos[i];
      target_raw_[i] = pos[i];
    }
    emitState();
  } else if (cmd == "calib_capture_zero") {
    if (!connected_) throw std::runtime_error("机器人未连接");
    if (arm_torque_) throw std::runtime_error("请先点击“松开出力”再记录零位");
    ArmArr pos{};
    syncReadArm6(pos, 3);
    for (int i = 0; i < 5; ++i) zero_urdf_raw_[i] = pos[i];
    kin_.setZeroRaw(zero_urdf_raw_);
    recomputeIkBounds();
    ik_q_ = kin_.rawToQ({pos[0], pos[1], pos[2], pos[3], pos[4]});
    ik_q_valid_ = true;
    saveZeroCalib();
    setArmTorque(true);
    emitState();
  } else if (cmd == "calib_joint_zero") {
    if (!connected_) throw std::runtime_error("机器人未连接");
    std::string name = msg.value("name", std::string(""));
    int idx = -1;
    for (int i = 0; i < 5; ++i)
      if (kIkMotorNames[i] == name) idx = i;
    if (idx < 0) throw std::runtime_error("未知关节: " + name);
    double phys_deg = msg.value("physDeg", 0.0);
    std::vector<int64_t> val;
    std::string err;
    if (!bus_->syncReadReg("present_position", {armId(idx)}, val, 3, err)) throw std::runtime_error(err);
    double raw_now = static_cast<double>(val[0]);
    double new_zero = raw_now - phys_deg * kTicksPerDeg;
    zero_urdf_raw_[idx] = clampd(new_zero, 0.0, 4095.0);
    kin_.setZeroRaw(zero_urdf_raw_);
    pos_raw_meas_[idx] = static_cast<int>(std::nearbyint(raw_now));
    recomputeIkBounds();
    saveZeroCalib();
    emitState();
  } else if (cmd == "calib_reset") {
    std::remove(calib_file_.c_str());
    has_saved_calib_ = false;
    if (hw_min_[0] != 0 || hw_max_[0] != 0) {
      std::array<int, 5> mn{}, mx{};
      for (int i = 0; i < 5; ++i) {
        mn[i] = hw_min_[i];
        mx[i] = hw_max_[i];
      }
      zero_urdf_raw_ = ArmKinematics::estimateZeroRaw(mn, mx);
      kin_.setZeroRaw(zero_urdf_raw_);
      recomputeIkBounds();
    }
    emitState();
  } else if (cmd == "arm_torque") {
    setArmTorque(msg.value("enable", true));
  } else if (cmd == "estop") {
    setEstop(msg.value("active", true));
  } else {
    throw std::runtime_error("未知命令: " + cmd);
  }
  return result;
}

void Controller::tick(double dt) {
  if (!connected_ || !bus_->isOpen()) return;

  try {
    auto now = std::chrono::steady_clock::now();

    double tx = base_target_[0], ty = base_target_[1], tth = base_target_[2];
    double since_base = std::chrono::duration<double>(now - last_base_cmd_time_).count();
    if (since_base > 0.35 || estop_) {
      tx = ty = tth = 0.0;
    }

    double c[3] = {base_cur_[0], base_cur_[1], base_cur_[2]};
    double t[3] = {tx, ty, tth};
    for (int i = 0; i < 3; ++i) {
      double slew = std::abs(t[i]) > std::abs(c[i]) ? 4.0 : 8.0;
      double step = slew * dt;
      double nc = c[i] + std::max(-step, std::min(step, t[i] - c[i]));
      if (std::abs(nc) < 0.005) nc = 0.0;
      base_cur_[i] = nc;
    }

    const auto& prof = kProfiles[static_cast<int>(speed_level_)];
    double vx = base_cur_[0] * prof.lin;
    double vy = base_cur_[1] * prof.lin;
    double vth = base_cur_[2] * prof.ang;
    BaseIntArr wheel_vel = bodyToWheelRaw(vx, vy, vth);
    std::vector<int64_t> wv64 = {wheel_vel[0], wheel_vel[1], wheel_vel[2]};
    syncWriteRetry("goal_velocity", baseIds(), wv64, 1);

    if (arm_torque_ && !estop_) {
      if (ik_active_ && ee_goal_valid_ && ik_q_valid_) {
        auto res = kin_.ik(ee_goal_pos_, ik_q_, ee_rot_ref_, true, 1.0, 0.025, 0.09, 10, 0.0015);
        ik_q_ = res.q;
        auto raw = kin_.qToRaw(ik_q_);
        for (int i = 0; i < 5; ++i) {
          target_raw_[i] = std::min(ik_hi_raw_[i], std::max(ik_lo_raw_[i], raw[i]));
        }
      }

      std::vector<int64_t> next_cmd(6);
      for (int i = 0; i < kArmCount; ++i) {
        double speed_ticks = (i == 5) ? 1700.0 : 950.0;
        double cur = cmd_raw_[i], tgt = target_raw_[i];
        double step = speed_ticks * dt;
        double diff = tgt - cur;
        double nxt = std::abs(diff) <= step ? tgt : cur + std::copysign(step, diff);
        cmd_raw_[i] = nxt;
        next_cmd[i] = static_cast<int64_t>(std::nearbyint(nxt));
      }
      syncWriteRetry("goal_position", armIds(), next_cmd, 1);
    }

    double since_telem = std::chrono::duration<double>(now - last_telem_time_).count();
    if (since_telem >= 0.1) {
      last_telem_time_ = now;
      bool ok_pos = false, ok_vel = false;
      std::vector<int64_t> pos, wv;
      std::string err1, err2;
      ok_pos = bus_->syncReadReg("present_position", armIds(), pos, 3, err1);
      ok_vel = bus_->syncReadReg("present_velocity", baseIds(), wv, 3, err2);
      if (ok_pos && ok_vel) {
        for (int i = 0; i < kArmCount; ++i) pos_raw_meas_[i] = static_cast<int>(pos[i]);
        for (int i = 0; i < kBaseCount; ++i) wheel_vel_raw_[i] = static_cast<int>(wv[i]);
        base_meas_ = wheelRawToBody(wheel_vel_raw_[0], wheel_vel_raw_[1], wheel_vel_raw_[2]);
        last_good_comm_ = now;
      } else {
        double blackout = std::chrono::duration<double>(now - last_good_comm_).count();
        if (blackout > 2.0) {
          throw std::runtime_error("持续 2 秒无法读取电机反馈：" + (!ok_pos ? err1 : err2));
        }
        std::cerr << "[lekiwi][warn] transient feedback read skipped: " << err1 << " " << err2 << std::endl;
      }
      emitState();
    }

    if (std::chrono::duration<double>(now - last_volt_time_).count() >= 1.0) {
      last_volt_time_ = now;
      std::vector<int64_t> v;
      std::string err;
      if (bus_->syncReadReg("present_voltage", {1}, v, 2, err) && !v.empty()) {
        voltage_ = roundTo(static_cast<double>(v[0]) / 10.0, 1);
      }
    }
  } catch (const std::exception& e) {
    has_error_ = true;
    error_ = std::string("运行中通信异常：") + e.what();
    std::cerr << "[lekiwi] runtime comm error: " << error_ << std::endl;
    cleanupHardware();
    emitState();
  }
}

void Controller::emitState() {
  last_telem_time_ = std::chrono::steady_clock::now();

  nlohmann::json pos_deg = nlohmann::json::object();
  nlohmann::json tgt_deg = nlohmann::json::object();
  nlohmann::json bounds = nlohmann::json::object();
  for (int i = 0; i < 5; ++i) {
    double z = zero_raw_[i];
    double p = pos_raw_meas_[i];
    double t = cmd_raw_[i];
    pos_deg[kArmNames[i]] = roundTo((p - z) * kDegPerTick, 1);
    tgt_deg[kArmNames[i]] = roundTo((t - z) * kDegPerTick, 1);
    double lo = (lo_raw_[i] - z) * kDegPerTick;
    double hi = (hi_raw_[i] - z) * kDegPerTick;
    bounds[kArmNames[i]] = {roundTo(std::min(lo, -0.1), 1), roundTo(std::max(hi, 0.1), 1)};
  }

  double g_lo = lo_raw_[5], g_hi = hi_raw_[5];
  double g_span = std::max(1.0, g_hi - g_lo);
  int g_val = static_cast<int>(std::nearbyint((cmd_raw_[5] - g_lo) / g_span * 100.0));
  int g_pos = static_cast<int>(std::nearbyint((pos_raw_meas_[5] - g_lo) / g_span * 100.0));
  g_pos = std::max(0, std::min(100, g_pos));

  const auto& prof = kProfiles[static_cast<int>(speed_level_)];

  nlohmann::json q_deg = nlohmann::json::object();
  nlohmann::json raw_pos = nlohmann::json::object();
  for (int i = 0; i < 5; ++i) {
    q_deg[kIkMotorNames[i]] = 0.0;
  }
  nlohmann::json ik = {
      {"active", ik_active_},
      {"pos", {0.23, 0.0, 0.2}},
      {"desiredPos", {0.23, 0.0, 0.2}},
      {"targetPos", {0.23, 0.0, 0.2}},
      {"links", nlohmann::json::array()},
      {"targetLinks", nlohmann::json::array()},
      {"qRad", {0, 0, 0, 0, 0}},
      {"qTargetRad", {0, 0, 0, 0, 0}},
      {"qDeg", q_deg},
      {"rawPos", raw_pos},
      {"calibrated", has_saved_calib_},
      {"posErr", 0.0},
      {"reachable", true}};

  if (has_zero_urdf_ && !pos_raw_meas_.empty()) {
    bool all_present = true;
    for (int i = 0; i < 5; ++i) {
      (void)pos_raw_meas_[i];
    }
    (void)all_present;
    QArr q_meas = kin_.rawToQ({static_cast<double>(pos_raw_meas_[0]), static_cast<double>(pos_raw_meas_[1]),
                               static_cast<double>(pos_raw_meas_[2]), static_cast<double>(pos_raw_meas_[3]),
                               static_cast<double>(pos_raw_meas_[4])});
    QArr q_tgt = kin_.rawToQ({target_raw_[0], target_raw_[1], target_raw_[2], target_raw_[3], target_raw_[4]});
    Vec3 p_meas = kin_.forwardPos(q_meas);
    Vec3 p_tgt = kin_.forwardPos(q_tgt);
    auto sk_meas = kin_.skeleton(q_meas);
    auto sk_tgt = kin_.skeleton(q_tgt);

    auto fmtSkel = [](const std::array<Vec3, 5>& sk) {
      nlohmann::json arr = nlohmann::json::array();
      for (const auto& pt : sk) arr.push_back({roundTo(pt[0], 4), roundTo(pt[1], 4), roundTo(pt[2], 4)});
      return arr;
    };
    Vec3 dpos = ee_goal_valid_ ? ee_goal_pos_ : p_tgt;
    double perr = 0.0;
    if (ee_goal_valid_) {
      double dx = dpos[0] - p_tgt[0], dy = dpos[1] - p_tgt[1], dz = dpos[2] - p_tgt[2];
      perr = std::sqrt(dx * dx + dy * dy + dz * dz);
    }

    q_deg.clear();
    for (int i = 0; i < 5; ++i) {
      q_deg[kIkMotorNames[i]] = roundTo(q_meas[i] * 180.0 / kPi, 1);
      raw_pos[kIkMotorNames[i]] = pos_raw_meas_[i];
    }

    ik = {
        {"active", ik_active_},
        {"pos", {roundTo(p_meas[0], 4), roundTo(p_meas[1], 4), roundTo(p_meas[2], 4)}},
        {"desiredPos", {roundTo(dpos[0], 4), roundTo(dpos[1], 4), roundTo(dpos[2], 4)}},
        {"targetPos", {roundTo(p_tgt[0], 4), roundTo(p_tgt[1], 4), roundTo(p_tgt[2], 4)}},
        {"links", fmtSkel(sk_meas)},
        {"targetLinks", fmtSkel(sk_tgt)},
        {"qRad", {roundTo(q_meas[0], 5), roundTo(q_meas[1], 5), roundTo(q_meas[2], 5), roundTo(q_meas[3], 5), roundTo(q_meas[4], 5)}},
        {"qTargetRad", {roundTo(q_tgt[0], 5), roundTo(q_tgt[1], 5), roundTo(q_tgt[2], 5), roundTo(q_tgt[3], 5), roundTo(q_tgt[4], 5)}},
        {"qDeg", q_deg},
        {"rawPos", raw_pos},
        {"calibrated", has_saved_calib_},
        {"posErr", roundTo(perr, 4)},
        {"reachable", perr <= kTolIk}};
  }

  bool base_active = std::abs(base_cur_[0]) > 0.01 || std::abs(base_cur_[1]) > 0.01 || std::abs(base_cur_[2]) > 0.01;

  nlohmann::json state = {
      {"type", "state"},
      {"connected", connected_},
      {"connecting", connecting_},
      {"error", has_error_ ? nlohmann::json(error_) : nlohmann::json(nullptr)},
      {"estop", estop_},
      {"armTorque", arm_torque_},
      {"port", port_},
      {"voltage", voltage_},
      {"speedLevel", prof.name},
      {"base",
       {{"x", roundTo(base_cur_[0] * prof.lin, 3)},
        {"y", roundTo(base_cur_[1] * prof.lin, 3)},
        {"theta", roundTo(base_cur_[2] * prof.ang, 1)},
        {"active", base_active},
        {"meas", {{"x", roundTo(base_meas_[0], 3)}, {"y", roundTo(base_meas_[1], 3)}, {"theta", roundTo(base_meas_[2], 1)}}}}},
      {"wheels", {wheel_vel_raw_[0], wheel_vel_raw_[1], wheel_vel_raw_[2]}},
      {"arm", {{"posDeg", pos_deg}, {"targetDeg", tgt_deg}, {"bounds", bounds}}},
      {"gripper", {{"value", g_val}, {"pos", g_pos}}},
      {"ik", ik}};

  std::string payload = state.dump();
  {
    std::lock_guard<std::mutex> lk(state_m_);
    latest_state_json_ = payload;
  }

  std::vector<std::function<void(const std::string&)>> cbs;
  {
    std::lock_guard<std::mutex> lk(listen_m_);
    cbs.reserve(listeners_.size());
    for (auto& kv : listeners_) cbs.push_back(kv.second);
  }
  for (auto& cb : cbs) {
    try {
      cb(payload);
    } catch (...) {
    }
  }
}

}  // namespace lekiwi
