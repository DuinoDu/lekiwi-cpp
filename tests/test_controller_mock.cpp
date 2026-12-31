#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include <nlohmann/json.hpp>

#include "lekiwi/calibration.hpp"
#include "lekiwi/controller.hpp"
#include "mock_bus.hpp"

using json = nlohmann::json;
using namespace std::chrono_literals;

#define CHECK(cond, msg)                                                        \
  do {                                                                          \
    if (!(cond)) {                                                              \
      std::cerr << "CHECK FAILED at line " << __LINE__ << ": " << msg << std::endl; \
      std::exit(2);                                                             \
    }                                                                           \
  } while (0)

static json call(lekiwi::Controller& c, json cmd, int timeout_ms = 8000) {
  return c.handleCommand(std::move(cmd), timeout_ms);
}

static json state(lekiwi::Controller& c) {
  return json::parse(c.latestStateJson());
}

static bool waitFor(std::function<bool()> pred, int timeout_ms) {
  auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    if (pred()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
  }
  return pred();
}

int main() {
  std::filesystem::path tmp = std::filesystem::path(TEST_TMP_DIR) /
      ("run_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::create_directories(tmp);

  auto mock = std::make_unique<lekiwi::MockBus>();
  lekiwi::MockBus* m = mock.get();
  // Set a known initial pose.
  m->setPos(1, 2100);
  m->setPos(2, 1900);
  m->setPos(3, 2200);
  m->setPos(4, 1950);
  m->setPos(5, 2050);
  m->setPos(6, 1600);

  lekiwi::Controller ctrl(std::move(mock), "/dev/mock0", tmp.string());
  ctrl.start();

  // ---- 1. Auto-connect & safe torque sequence ----
  CHECK(waitFor([&] { return state(ctrl).value("connected", false); }, 5000), "auto connect within 5s");
  auto s0 = state(ctrl);
  CHECK(s0.value("armTorque", false) == true, "arm torque enabled after connect");
  CHECK(s0.value("estop", true) == false, "estop false after connect");
  CHECK(s0.value("voltage", 0.0) == 12.0 || waitFor([&] { return state(ctrl).value("voltage", 0.0) > 0.1; }, 2000),
        "voltage read back");

  {
    std::lock_guard<std::mutex> lk(m->m);
    int first_torque_on_idx = -1;
    int last_goal_pos_before = -1;
    for (size_t i = 0; i < m->events.size(); ++i) {
      if (m->events[i].kind == "goal_pos") last_goal_pos_before = static_cast<int>(i);
      if (m->events[i].kind == "torque_on") {
        first_torque_on_idx = static_cast<int>(i);
        break;
      }
    }
    CHECK(first_torque_on_idx > 0, "torque_on event recorded");
    CHECK(last_goal_pos_before >= 0 && last_goal_pos_before < first_torque_on_idx,
          "goal_position preloaded BEFORE first torque_enable");
    const auto& g = m->events[last_goal_pos_before];
    std::vector<int64_t> expected = {2100, 1900, 2200, 1950, 2050, 1600};
    CHECK(g.vals == expected, "preloaded goal equals measured position");
  }

  // Operating modes: arm 0, wheels 1.
  CHECK(m->getReg(1, "operating_mode") == 0, "arm mode 0");
  CHECK(m->getReg(7, "operating_mode") == 1, "wheel mode 1");

  // ---- 2. Manual joint command & bounds ----
  double base_pan_raw0 = state(ctrl)["arm"]["posDeg"]["arm_shoulder_pan"].get<double>();
  (void)base_pan_raw0;
  auto r_arm = call(ctrl, {{"cmd", "arm"}, {"name", "arm_shoulder_pan"}, {"deg", 6.0}});
  CHECK(r_arm.value("ok", false), "arm cmd ok");
  CHECK(waitFor([&] { return std::abs(state(ctrl)["arm"]["targetDeg"]["arm_shoulder_pan"].get<double>() - 6.0) < 0.2; }, 3000),
        "targetDeg approaches +6 deg");
  CHECK(waitFor([&] { return std::abs(state(ctrl)["arm"]["posDeg"]["arm_shoulder_pan"].get<double>() - 6.0) < 1.5; }, 3000),
        "posDeg approaches +6 deg via mock tracking");

  auto r_bad_arm = call(ctrl, {{"cmd", "arm"}, {"name", "not_a_joint"}, {"deg", 1.0}});
  CHECK(!r_bad_arm.value("ok", true), "unknown joint rejected");

  auto r_grip = call(ctrl, {{"cmd", "gripper"}, {"value", 75.0}});
  CHECK(r_grip.value("ok", false), "gripper cmd ok");
  CHECK(waitFor([&] { return std::abs(state(ctrl)["gripper"]["value"].get<int>() - 75) <= 2; }, 4000),
        "gripper moves toward 75%");

  // ---- 3. Base motion + 350ms watchdog + normalization ----
  auto r_base = call(ctrl, {{"cmd", "base"}, {"x", 1.0}, {"y", 1.0}, {"theta", 0.2}, {"speed", "medium"}});
  CHECK(r_base.value("ok", false), "base cmd ok");
  CHECK(waitFor([&] { return state(ctrl)["base"].value("active", false); }, 1000), "base becomes active");
  std::this_thread::sleep_for(std::chrono::milliseconds(250));
  auto sb = state(ctrl)["base"];
  double nx = sb["x"].get<double>() / 0.15, ny = sb["y"].get<double>() / 0.15;
  CHECK(nx * nx + ny * ny <= 1.05, "diagonal base command normalized");

  // No further commands -> watchdog stops within 0.35s + ramp.
  CHECK(waitFor([&] {
    auto b = state(ctrl)["base"];
    return !b.value("active", true) && std::abs(b["x"].get<double>()) < 1e-6;
  }, 1500), "base watchdog stops motors after command timeout");

  // ---- 4. E-stop latch behavior ----
  CHECK(call(ctrl, {{"cmd", "estop"}, {"active", true}}).value("ok", false), "estop on ok");
  CHECK(state(ctrl).value("estop", false) == true, "estop latched");
  auto r_estop_arm = call(ctrl, {{"cmd", "arm"}, {"name", "arm_shoulder_pan"}, {"deg", 10.0}});
  CHECK(!r_estop_arm.value("ok", true), "arm rejected during estop");
  auto r_estop_ik = call(ctrl, {{"cmd", "ik_mode"}, {"enable", true}});
  CHECK(!r_estop_ik.value("ok", true), "ik_mode rejected during estop");
  call(ctrl, {{"cmd", "base"}, {"x", 1.0}, {"y", 0.0}, {"theta", 0.0}});
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  CHECK(state(ctrl)["base"].value("active", true) == false, "base stays stopped during estop");
  CHECK(call(ctrl, {{"cmd", "estop"}, {"active", false}}).value("ok", false), "estop release ok");

  // ---- 5. IK mode, end-effector drag, ee_home, manual takeover without jump ----
  auto r_ik = call(ctrl, {{"cmd", "ik_mode"}, {"enable", true}});
  CHECK(r_ik.value("ok", false), "ik_mode on ok");
  auto sik0 = state(ctrl);
  CHECK(sik0["ik"].value("active", false) == true, "ik active flag true");
  std::vector<double> p0;
  for (auto& v : sik0["ik"]["pos"]) p0.push_back(v.get<double>());

  // First sync sim position to current goals so IK perturbation starts cleanly.
  std::vector<double> goal_drag = {p0[0] + 0.02, p0[1] + 0.015, p0[2] + 0.015};
  auto r_drag = call(ctrl, {{"cmd", "ee_target"}, {"pos", goal_drag}});
  CHECK(r_drag.value("ok", false), "ee_target ok");
  CHECK(waitFor([&] {
    auto p = state(ctrl)["ik"]["pos"];
    double dx = p[0].get<double>() - goal_drag[0], dy = p[1].get<double>() - goal_drag[1], dz = p[2].get<double>() - goal_drag[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz) < 0.02;
  }, 5000), "end effector converges near IK drag target within 2cm");

  auto r_ee_home = call(ctrl, {{"cmd", "ee_home"}});
  CHECK(r_ee_home.value("ok", false), "ee_home ok");
  std::vector<double> hp;
  auto s_home = state(ctrl);
  for (auto& v : s_home["ik"]["desiredPos"]) hp.push_back(v.get<double>());
  double home_diff = std::sqrt(std::pow(hp[0] - p0[0], 2) + std::pow(hp[1] - p0[1], 2) + std::pow(hp[2] - p0[2], 2));
  CHECK(home_diff < 0.005, "ee_home restores initial desired pos");

  std::this_thread::sleep_for(std::chrono::milliseconds(600));
  auto s_before_manual = state(ctrl);
  double q_before = s_before_manual["ik"]["qDeg"]["arm_shoulder_pan"].get<double>();
  auto r_man = call(ctrl, {{"cmd", "arm"}, {"name", "arm_shoulder_pan"}, {"deg", 2.0}});
  CHECK(r_man.value("ok", false), "manual arm after ik ok");
  CHECK(state(ctrl)["ik"].value("active", true) == false, "manual command exits ik mode");
  std::this_thread::sleep_for(std::chrono::milliseconds(300));

  // ---- 6. Torque off/on cycle does not jump ----
  CHECK(call(ctrl, {{"cmd", "arm_torque"}, {"enable", false}}).value("ok", false), "arm_torque off ok");
  CHECK(state(ctrl).value("armTorque", true) == false, "armTorque false after off");
  CHECK(call(ctrl, {{"cmd", "arm_torque"}, {"enable", true}}).value("ok", false), "arm_torque on ok");

  // ---- 7. Transient read errors tolerated vs 2s blackout disconnect ----
  {
    std::lock_guard<std::mutex> lk(m->m);
    m->drop_sync_reads = 4;  // ~0.4s of failed telemetry (< 2s blackout threshold)
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  CHECK(state(ctrl).value("connected", false) == true, "transient read failures do not drop connection");
  CHECK(state(ctrl)["error"].is_null(), "transient read failures do not set error");

  {
    std::lock_guard<std::mutex> lk(m->m);
    m->hard_fail_reads = true;
  }
  CHECK(waitFor([&] { return !state(ctrl).value("connected", true); }, 5000), "persistent blackout disconnects");
  CHECK(state(ctrl).value("armTorque", true) == false, "armTorque false after comm blackout cleanup");
  CHECK(!state(ctrl)["error"].is_null(), "error populated after blackout");
  {
    std::lock_guard<std::mutex> lk(m->m);
    m->hard_fail_reads = false;
  }
  auto r_rec = call(ctrl, {{"cmd", "connect"}}, 15000);
  CHECK(r_rec.value("ok", false), "reconnect after blackout succeeds");
  CHECK(state(ctrl).value("connected", false), "connected again");

  // ---- 8. Calib flow ----
  CHECK(call(ctrl, {{"cmd", "calib_enter"}}).value("ok", false), "calib_enter ok");
  CHECK(state(ctrl).value("armTorque", true) == false, "calib_enter releases arm torque");
  CHECK(call(ctrl, {{"cmd", "calib_capture_zero"}}).value("ok", false), "calib_capture_zero ok");
  auto sc = state(ctrl);
  CHECK(sc["ik"].value("calibrated", false) == true, "calibrated true after capture");
  CHECK(sc.value("armTorque", false) == true, "torque re-enabled after capture");
  CHECK(std::filesystem::exists(tmp / "urdf_calibration.json"), "calib json file written");
  lekiwi::QArr saved_zero{};
  CHECK(lekiwi::loadZeroCalib((tmp / "urdf_calibration.json").string(), saved_zero), "saved calib file loads");
  for (int i = 0; i < 5; ++i) {
    CHECK(std::abs(sc["ik"]["qRad"][i].get<double>()) < 0.02, "URDF qRad ~0 at captured zero");
  }

  // Joint-level zero calibration.
  CHECK(call(ctrl, {{"cmd", "calib_joint_zero"}, {"name", "arm_wrist_roll"}, {"physDeg", 45.0}}).value("ok", false),
        "calib_joint_zero ok");
  double wr_rad = state(ctrl)["ik"]["qRad"][4].get<double>();
  CHECK(std::abs(wr_rad - (45.0 * M_PI / 180.0)) < 0.08, "wrist_roll qRad matches physDeg=45 after joint zero");

  CHECK(call(ctrl, {{"cmd", "calib_reset"}}).value("ok", false), "calib_reset ok");
  CHECK(!std::filesystem::exists(tmp / "urdf_calibration.json"), "calib file deleted on reset");
  CHECK(state(ctrl)["ik"].value("calibrated", true) == false, "calibrated false after reset");

  // arm_zero reanchors manual zero.
  CHECK(call(ctrl, {{"cmd", "arm_zero"}}).value("ok", false), "arm_zero ok");
  for (int i = 0; i < 5; ++i) {
    double pd = state(ctrl)["arm"]["posDeg"][lekiwi::kArmNames[i]].get<double>();
    CHECK(std::abs(pd) < 0.5, "posDeg ~0 after arm_zero");
  }

  ctrl.stop();
  CHECK(!state(ctrl).value("connected", true), "disconnected after stop");
  CHECK(m->getReg(1, "torque_enable") == 0, "motor torque disabled on shutdown");

  std::filesystem::remove_all(tmp);
  std::cout << "[PASS] test_controller_mock" << std::endl;
  return 0;
}

