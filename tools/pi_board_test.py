#!/usr/bin/env python3
"""Run complete LeKiwi C++ acceptance tests on the Raspberry Pi board."""
import argparse
import json
import math
import os
import subprocess
import sys
import time
import urllib.error
import urllib.request

parser = argparse.ArgumentParser()
parser.add_argument("--host", default="192.168.1.8")
parser.add_argument("--user", required=True)
parser.add_argument("--password", default="")
args = parser.parse_args()

BASE = f"http://{args.host}:8080"
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
results = []


def record(name, ok, detail=""):
    status = "PASS" if ok else "FAIL"
    results.append((name, ok, detail))
    print(f"[{status}] {name}: {detail}", flush=True)


def run_ssh(cmd, timeout=60, need_root=False):
    if need_root and args.user != "root":
        ssh_cmd = ["ssh", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=no",
                   "-o", "ConnectTimeout=8", f"{args.user}@{args.host}", f"sudo -S -p '' {cmd}"]
        return subprocess.run(ssh_cmd, input=(args.password + "\n") if args.password else "\n",
                              capture_output=True, text=True, timeout=timeout)
    ssh_cmd = ["ssh", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=no",
               "-o", "ConnectTimeout=8", f"{args.user}@{args.host}", cmd]
    return subprocess.run(ssh_cmd, capture_output=True, text=True, timeout=timeout)


def api_state():
    with urllib.request.urlopen(BASE + "/api/state", timeout=5) as r:
        return json.loads(r.read())["state"]


def api_cmd(cmd, expect_ok=True, timeout=20):
    body = json.dumps(cmd).encode()
    req = urllib.request.Request(BASE + "/api/cmd", data=body,
                                 headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            j = json.loads(r.read())
            code = r.status
    except urllib.error.HTTPError as e:
        j = json.loads(e.read())
        code = e.code
    if expect_ok:
        assert code == 200 and j.get("ok") is True, f"{cmd} failed: code={code} body={j}"
    return code, j


def wait_pred(pred, timeout_s, interval=0.08):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(interval)
    return bool(pred())


# ---------- 1. Board info ----------
r = run_ssh("uname -m; cat /proc/device-tree/model 2>/dev/null; echo; grep MemTotal /proc/meminfo; head -n 2 /etc/os-release; ls -l /dev/lekiwi /dev/ttyACM* /dev/ttyUSB* 2>/dev/null; true")
record("板卡硬件与系统信息", r.returncode == 0 and "aarch64" in r.stdout, r.stdout.replace("\n", " | "))

# ---------- 2. Unit tests compiled for aarch64 running ON the Pi ----------
for t in ["test_feetech_frames", "test_serial_pty", "test_kinematics_parity", "test_controller_mock"]:
    t0 = time.monotonic()
    r = run_ssh(f"/opt/lekiwi/tests/{t} 2>&1", timeout=90)
    dt = time.monotonic() - t0
    tail = " ".join(r.stdout.strip().splitlines()[-3:])
    record(f"板载单测 {t}", r.returncode == 0, f"耗时 {dt:.2f}s, rc={r.returncode}, {tail}")

# ---------- 3. Service status & resource usage ----------
r = run_ssh("systemctl is-active lekiwi; systemctl is-enabled lekiwi", need_root=False)
active_ok = "active\n" in r.stdout and "enabled" in r.stdout
record("systemd 自启与运行状态", active_ok, r.stdout.strip().replace("\n", " / "))

r = run_ssh(
    "PID=$(pgrep -f '/opt/lekiwi/lekiwi-server' | head -n1); "
    "grep VmRSS /proc/$PID/status; "
    "U1=$(awk '{print $14+$15}' /proc/$PID/stat); sleep 2; U2=$(awk '{print $14+$15}' /proc/$PID/stat); "
    "echo CPU_TICKS_DELTA=$((U2-U1)); ls /proc/$PID/task | wc -l"
)
mem_kb = 0
cpu_pct = 0.0
for line in r.stdout.splitlines():
    if "VmRSS" in line:
        mem_kb = int(line.split()[1])
    if "CPU_TICKS_DELTA=" in line:
        cpu_pct = int(line.split("=")[1]) / 2.0 * 100.0 / 100.0  # 100 ticks per sec -> %cpu = delta/2
        cpu_pct = int(line.split("=")[1]) * 100.0 / 200.0
record("板端进程内存与 CPU 占用", 0 < mem_kb < 150 * 1024, f"RSS={mem_kb/1024:.1f} MB, CPU≈{cpu_pct:.1f}%, {r.stdout.splitlines()[-1] if r.stdout.splitlines() else ''}")

# ---------- 4. HTTP static & API ----------
try:
    with urllib.request.urlopen(BASE + "/api/health", timeout=3) as resp:
        h = json.loads(resp.read())
    record("HTTP /api/health", h.get("ok") is True, str(h))
except Exception as e:
    record("HTTP /api/health", False, str(e))

st = api_state()
record("自动连接真机 9 个电机", st.get("connected") is True and st.get("estop") is False and st.get("armTorque") is True,
       f"connected={st.get('connected')}, voltage={st.get('voltage')}, error={st.get('error')}, speedLevel={st.get('speedLevel')}")

with urllib.request.urlopen(BASE + "/", timeout=5) as resp:
    html = resp.read().decode()
record("首页 index.html", resp.status == 200 and 'id="root"' in html, f"status={resp.status} bytes={len(html)}")

import glob
local_stls = sorted(glob.glob(os.path.join(ROOT, "app/dist/models/*.stl")))
stl_ok = 0
for p in local_stls:
    rel = "/models/" + os.path.basename(p)
    with urllib.request.urlopen(BASE + rel, timeout=5) as resp:
        data = resp.read()
        if resp.status == 200 and len(data) == os.path.getsize(p):
            stl_ok += 1
record("全部 13 个 URDF STL 模型由树莓派提供", stl_ok == 13, f"{stl_ok}/{len(local_stls)} 字节完全一致")

# SSE frames
t0 = time.time()
sse_lines = []
try:
    resp = urllib.request.urlopen(BASE + "/api/events", timeout=4)
    resp.fp.raw._sock.settimeout(3) if hasattr(resp.fp, "raw") else None
    while time.time() - t0 < 2.2 and len(sse_lines) < 2:
        line = resp.readline().decode()
        if line.startswith("data: "):
            sse_lines.append(json.loads(line[6:]))
    resp.close()
    record("SSE 实时状态推送", len(sse_lines) >= 2, f"2.2s 内收到 {len(sse_lines)} 帧")
except Exception as e:
    record("SSE 实时状态推送", False, str(e))

# ---------- 5. Real hardware motion tests (gentle & restore) ----------
try:
    if api_state().get("estop"):
        api_cmd({"cmd": "estop", "active": False})

    # 5a. Base forward pulse (sampled) + 360 directions + watchdog stop
    peak_w = 0
    peak_meas_x = 0.0
    max_cmd_x = 0.0
    t_end = time.time() + 0.9
    while time.time() < t_end:
        api_cmd({"cmd": "base", "x": 1.0, "y": 0.0, "theta": 0.0, "speed": "low"})
        s_b = api_state()
        max_cmd_x = max(max_cmd_x, abs(s_b["base"]["x"]))
        peak_w = max(peak_w, max(abs(w) for w in s_b["wheels"]))
        peak_meas_x = max(peak_meas_x, abs(s_b["base"]["meas"]["x"]))
        time.sleep(0.08)
    time.sleep(0.7)
    sb_after = api_state()["base"]
    w_after = api_state()["wheels"]
    stopped = (not sb_after["active"]) and all(abs(w) < 30 for w in w_after) and abs(sb_after["meas"]["x"]) < 0.01
    record("底盘前进与 350ms 看门狗停轮（编码器实测验证）", max_cmd_x > 0.05 and peak_w > 100 and peak_meas_x > 0.02 and stopped,
           f"指令峰值={max_cmd_x:.3f} m/s, 实测峰值={peak_meas_x:.3f} m/s, 峰值轮速 raw={peak_w}; 停后 active={sb_after['active']}, 轮速={w_after}")

    # 360 lateral (y) & rotation (theta) short pulses
    lat_meas = 0.0
    t_end = time.time() + 0.6
    while time.time() < t_end:
        api_cmd({"cmd": "base", "x": 0.0, "y": 0.8, "theta": 0.0, "speed": "low"})
        lat_meas = max(lat_meas, abs(api_state()["base"]["meas"]["y"]))
        time.sleep(0.08)
    time.sleep(0.4)
    turn_meas = 0.0
    t_end = time.time() + 0.6
    while time.time() < t_end:
        api_cmd({"cmd": "base", "x": 0.0, "y": 0.0, "theta": 0.8, "speed": "low"})
        turn_meas = max(turn_meas, abs(api_state()["base"]["meas"]["theta"]))
        time.sleep(0.08)
    time.sleep(0.5)
    record("全向横向移动与原地转向编码器反馈", lat_meas > 0.01 and turn_meas > 2.0,
           f"横向实测峰值={lat_meas:.4f} m/s, 转向实测峰值={turn_meas:.1f} deg/s")

    # 5b. Wrist roll small step (safe joint) and restore
    wr0 = api_state()["arm"]["posDeg"]["arm_wrist_roll"]
    api_cmd({"cmd": "arm", "name": "arm_wrist_roll", "deg": wr0 + 6.0})
    ok_mv = wait_pred(lambda: abs(api_state()["arm"]["posDeg"]["arm_wrist_roll"] - (wr0 + 6.0)) < 2.0, 3.0)
    pos_during = api_state()["arm"]["posDeg"]["arm_wrist_roll"]
    api_cmd({"cmd": "arm", "name": "arm_wrist_roll", "deg": wr0})
    ok_back = wait_pred(lambda: abs(api_state()["arm"]["posDeg"]["arm_wrist_roll"] - wr0) < 1.5, 3.0)
    record("机械臂单关节小幅转动并归位", ok_mv and ok_back, f"初始 {wr0}° -> {pos_during}° -> 回到 {api_state()['arm']['posDeg']['arm_wrist_roll']}°")

    # 5c. Gripper move & restore
    g0 = api_state()["gripper"]["value"]
    gt = g0 + 12 if g0 < 75 else g0 - 12
    api_cmd({"cmd": "gripper", "value": gt})
    ok_g = wait_pred(lambda: abs(api_state()["gripper"]["value"] - gt) <= 3, 3.0)
    g_mid = api_state()["gripper"]
    api_cmd({"cmd": "gripper", "value": g0})
    wait_pred(lambda: abs(api_state()["gripper"]["value"] - g0) <= 3, 3.0)
    record("夹爪开合控制与恢复", ok_g, f"{g0}% -> {g_mid} (pos={g_mid['pos']}%) -> 恢复到 {api_state()['gripper']['value']}%")

    # 5d. IK mode entry (no jump), small EE drag, ee_home, exit
    q_before = api_state()["ik"]["qRad"]
    api_cmd({"cmd": "ik_mode", "enable": True})
    s_ik0 = api_state()
    q_after = s_ik0["ik"]["qRad"]
    entry_jump = max(abs(a - b) for a, b in zip(q_before, q_after))
    d0 = s_ik0["ik"]["desiredPos"]
    goal = [d0[0] + 0.02, d0[1] + 0.015, d0[2] + 0.01]
    api_cmd({"cmd": "ee_target", "pos": goal})
    ok_ee = wait_pred(lambda: math.dist(api_state()["ik"]["targetPos"], goal) < 0.025, 4.0)
    p_reach = api_state()["ik"]
    api_cmd({"cmd": "ee_home"})
    home_d = wait_pred(lambda: math.dist(api_state()["ik"]["desiredPos"], d0) < 0.005, 2.0)
    api_cmd({"cmd": "ik_mode", "enable": False})
    exit_ok = not api_state()["ik"]["active"]
    record("IK 末端拖拽、无跳变进入、归位与退出", ok_ee and home_d and exit_ok and entry_jump < 0.03,
           f"进入跳变={entry_jump:.5f} rad, targetPos={p_reach['targetPos']}, posErr={p_reach['posErr']}")

    # 5e. E-stop latch
    api_cmd({"cmd": "estop", "active": True})
    code_arm, _ = api_cmd({"cmd": "arm", "name": "arm_wrist_roll", "deg": 5}, expect_ok=False)
    st_e = api_state()
    api_cmd({"cmd": "estop", "active": False})
    record("急停锁存、拒绝动作与解除", st_e["estop"] and code_arm == 409 and not api_state()["estop"],
           f"estop={st_e['estop']}, 急停中 arm 请求 HTTP={code_arm}")

    # 5f. Calib flow (non-destructive: reset afterwards)
    api_cmd({"cmd": "calib_enter"})
    arm_tq_off = not api_state()["armTorque"]
    api_cmd({"cmd": "calib_capture_zero"})
    sc = api_state()
    cap_ok = sc["ik"]["calibrated"] and sc["armTorque"] and all(abs(x) < 0.02 for x in sc["ik"]["qRad"])
    api_cmd({"cmd": "calib_reset"})
    reset_ok = not api_state()["ik"]["calibrated"]
    record("Calib 松出力→记录零位→恢复出力→重置", arm_tq_off and cap_ok and reset_ok,
           f"calib_enter 松力矩={arm_tq_off}, 零位 qRad={sc['ik']['qRad']}, reset 后 calibrated={not reset_ok}")

except Exception as e:
    record("真机运动测试异常", False, repr(e))
    try:
        api_cmd({"cmd": "estop", "active": False})
    except Exception:
        pass

# ---------- 6. Service restart resilience ----------
r = run_ssh("systemctl restart lekiwi", timeout=30, need_root=True)
rc_restart = r.returncode
ok_rec = wait_pred(lambda: api_state().get("connected") is True, 20.0, 0.4)
record("systemd 重启服务后自动重连机械臂", rc_restart == 0 and ok_rec,
       f"restart rc={rc_restart}, 重连后 connected={api_state().get('connected')}, voltage={api_state().get('voltage')}")

# ---------- 7. Headless Chrome CDP render from Pi-served frontend ----------
shot = os.path.join(ROOT, "lekiwi-cpp", "pi_console_screenshot.png")
btest = os.path.join(ROOT, "lekiwi-cpp", "tools", "pi_browser_test.py")
r = subprocess.run(["python3", btest, "--host", args.host, "--port", "8080", "--out", shot],
                   capture_output=True, text=True, timeout=60)
record("Chrome 无头浏览器加载树莓派 3D 控制台并渲染完整 STL",
       r.returncode == 0, (r.stdout.strip().splitlines()[-1] if r.stdout.strip() else "") + ("; " + r.stderr[-200:] if r.returncode != 0 else ""))

print("\n===== SUMMARY =====")
passed = sum(1 for _, ok, _ in results if ok)
print(f"{passed}/{len(results)} PASSED")
for name, ok, detail in results:
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}")
sys.exit(0 if passed == len(results) else 1)
