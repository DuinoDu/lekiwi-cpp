#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "lekiwi/feetech_bus.hpp"
#include "lekiwi/kinematics.hpp"
#include "lekiwi/types.hpp"

namespace lekiwi {

// 1:1 C++ port of robot_bridge.py. All hardware IO runs on one controller thread.
class Controller {
 public:
  Controller(std::unique_ptr<IBus> bus, std::string port, std::string config_dir);
  ~Controller();

  void start();  // Starts control thread and performs initial auto-connect.
  void stop();   // Idempotent; stops loop and disables hardware safely.

  nlohmann::json handleCommand(nlohmann::json cmd, int timeout_ms = 8000);
  std::string latestStateJson();

  // Listener callbacks MUST be non-blocking (called on controller thread).
  int addListener(std::function<void(const std::string&)> cb);
  void removeListener(int id);

 private:
  struct Task {
    nlohmann::json cmd;
    std::shared_ptr<std::promise<nlohmann::json>> promise;
  };

  void threadMain();
  void processTasks();
  void tick(double dt);
  void emitState();

  nlohmann::json dispatch(const nlohmann::json& msg);

  void connect();
  void disconnect();
  void configure();
  void cleanupHardware();
  void setTorque(const std::vector<int>& ids, bool enable, int num_retry);
  void writeAllTorque(const std::vector<int>& ids, bool enable, int num_retry);
  bool syncWriteRetry(const std::string& reg, const std::vector<int>& ids,
                      const std::vector<int64_t>& vals, int num_retry);
  void syncReadArm6(std::array<double, kArmCount>& out, int num_retry);

  void setArmTorque(bool enable);
  void setEstop(bool active);
  void reanchor(const std::array<double, kArmCount>& pos);
  void computeBounds(int idx, double span_deg, double& lo, double& hi) const;
  void recomputeIkBounds();
  void loadOrEstimateZero();
  void saveZeroCalib();

  BaseIntArr bodyToWheelRaw(double x, double y, double theta_deg) const;
  std::array<double, 3> wheelRawToBody(int l, int b, int r) const;

  std::unique_ptr<IBus> bus_;
  std::string port_;
  std::string config_dir_;
  std::string calib_file_;

  std::thread thread_;
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> started_{false};
  std::atomic<bool> cleanup_done_{false};

  std::mutex task_m_;
  std::condition_variable task_cv_;
  std::deque<Task> tasks_;

  std::mutex state_m_;
  std::string latest_state_json_;

  std::mutex listen_m_;
  std::map<int, std::function<void(const std::string&)>> listeners_;
  int next_listener_id_ = 1;

  // ---- State owned exclusively by controller thread ----
  bool connected_ = false;
  bool connecting_ = false;
  bool has_error_ = false;
  std::string error_;
  bool estop_ = false;
  bool arm_torque_ = false;

  ArmArr origin_raw_{};
  ArmArr zero_raw_{};
  ArmArr target_raw_{};
  ArmArr cmd_raw_{};
  ArmArr lo_raw_{};
  ArmArr hi_raw_{};
  ArmIntArr hw_min_{};
  ArmIntArr hw_max_{};
  ArmIntArr pos_raw_meas_{};
  BaseIntArr wheel_vel_raw_{0, 0, 0};
  std::array<double, 3> base_meas_{0, 0, 0};  // x m/s, y m/s, theta deg/s

  SpeedLevel speed_level_ = SpeedLevel::Low;
  std::array<double, 3> base_target_{0, 0, 0};
  std::array<double, 3> base_cur_{0, 0, 0};
  std::chrono::steady_clock::time_point last_base_cmd_time_{};
  double voltage_ = 0.0;
  std::chrono::steady_clock::time_point last_volt_time_{};
  std::chrono::steady_clock::time_point last_telem_time_{};
  std::chrono::steady_clock::time_point last_good_comm_{};
  std::chrono::steady_clock::time_point last_tick_{};

  ArmKinematics kin_;
  QArr zero_urdf_raw_{};
  bool has_zero_urdf_ = false;
  bool has_saved_calib_ = false;
  std::array<double, 5> ik_lo_raw_{};
  std::array<double, 5> ik_hi_raw_{};
  bool ik_active_ = false;
  Vec3 ee_goal_pos_{0.23, 0.0, 0.2};
  Vec3 ee_start_pos_{0.23, 0.0, 0.2};
  bool ee_goal_valid_ = false;
  std::array<double, 9> ee_rot_ref_{1, 0, 0, 0, 1, 0, 0, 0, 1};
  QArr ik_q_{};
  bool ik_q_valid_ = false;
};

}  // namespace lekiwi
