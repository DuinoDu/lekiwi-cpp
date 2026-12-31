# LeKiwi C++ Console (Raspberry Pi 3B Full-Stack Port)

[中文文档 / Chinese Documentation](README-zh.md)

A pure **C++20** rewrite of the LeKiwi robot console backend: serial communication, the STS3215 servo protocol, forward and inverse kinematics (FK / IK), the safety-oriented controller state machine, and an HTTP/SSE web server all run natively on the Raspberry Pi. The original **React + Three.js 3D web console is reused unchanged** and served directly by this single C++ process.

Deployed and validated with **all 21 board acceptance tests passing** on a **Raspberry Pi 3 Model B Rev 1.2 (1 GB RAM, Debian 13 Trixie / aarch64)**.

## Measured Performance & Resource Footprint

- Executable: `lekiwi-server`, fully static (`aarch64-linux-musl`), stripped size **~1.2 MB**, independent of the board's glibc version.
- Memory: measured RSS **~2 MB** at runtime (capped by systemd `MemoryMax=256M`).
- CPU: measured **~1.2%–2% of one core** during normal idle/control operation; overall board load average stays around 0.1.
- Web assets: the 13 official STL meshes (~15 MB total) are served directly by the Pi and finish loading in ~3–4 seconds over a LAN.

## Features (1:1 parity with the original Python bridge)

- **Omnidirectional base**: 360° movement (any forward/lateral combination), in-place rotation, three speed presets (`low` / `medium` / `high`), and a **350 ms command watchdog** that automatically zeroes wheel velocity.
- **Arm**: per-joint control for the 5 joints (with bounded travel limits), end-effector 3D drag with **damped least-squares IK** (free XYZ, planar XY-only, or Z-lift-only modes), return to drag start (`ee_home`), return to home anchor (`arm_home`), and re-anchor at the current pose (`arm_zero`).
- **Gripper**: 0–100% open/close control.
- **Calibration (Calib)**: release torque and hand-pose the arm, capture the URDF zero pose, per-joint physical angle offset tuning, and reset calibration. Saved atomically to `/opt/lekiwi/urdf_calibration.json` for persistence across reboots.
- **Safety mechanisms**:
  - Reads current positions and preloads `Goal_Position` **before enabling torque**, preventing jumps to stale goals;
  - Tolerates transient USB communication glitches and only disconnects (with torque disabled) after **2 seconds of continuous feedback loss**;
  - Latching emergency stop (**E-stop**) that rejects arm and IK commands and immediately stops the wheels while active;
  - Stops base velocity and disables motor torque on graceful shutdown (`SIGINT` / `SIGTERM` / normal exit).

## Hardware & Protocol Details

- Servo model: Feetech **STS3215** (`model_number = 777`), serial baud rate **1,000,000 bps** (8N1).
- Motor ID mapping:
  - IDs `1–5`: arm joints (`arm_shoulder_pan`, `arm_shoulder_lift`, `arm_elbow_flex`, `arm_wrist_flex`, `arm_wrist_roll`)
  - ID `6`: gripper (`arm_gripper`)
  - IDs `7, 8, 9`: base left, back, and right wheels (`base_left_wheel`, `base_back_wheel`, `base_right_wheel`, velocity mode)
- USB-to-serial adapter: WCH **CH343** (USB VID:PID `1a86:55d3`). On Linux (including Raspberry Pi OS) it typically binds to `cdc_acm` as `/dev/ttyACM0` (or `ttyUSB*` in other configurations).
- The udev rule (`deploy/99-lekiwi.rules`) matches these adapters and creates a stable symlink **`/dev/lekiwi`**, so the service finds the serial port regardless of whether it enumerates as `ttyACM*` or `ttyUSB*`.

## Repository Layout

```text
lekiwi-cpp/
├── CMakeLists.txt                 # Native CMake build & unit test definitions
├── include/lekiwi/                # Headers: types, serial_port, feetech_bus, kinematics, calibration, controller, http_server
├── src/
│   ├── serial_port_posix.cpp      # POSIX serial port (Linux B1000000, macOS IOSSIOSPEED, TIOCEXCL exclusive lock)
│   ├── feetech_bus.cpp            # STS3215 protocol: framing/CRC, sign-magnitude encoding, SYNC_READ/SYNC_WRITE, retries
│   ├── kinematics.cpp             # Pure C++ URDF forward kinematics and DLS inverse kinematics
│   ├── calibration.cpp            # urdf_calibration.json load/save (atomic .tmp rename)
│   ├── controller.cpp             # 30 Hz control thread & state machine (watchdog, torque, IK, E-stop, calib, fault tolerance)
│   ├── http_server.cpp            # cpp-httplib HTTP APIs, SSE streaming, and static file hosting
│   └── main.cpp                   # CLI argument parsing and graceful signal shutdown
├── generated/
│   └── kinematics_table.hpp       # 5-joint transform table generated from the official URDF (regenerate, do not hand-edit)
├── third_party/                   # Header-only libraries: httplib.h (v0.20.0), nlohmann/json.hpp (v3.11.3)
├── tests/
│   ├── test_feetech_frames.cpp    # Protocol packet & register encoding unit tests
│   ├── test_serial_pty.cpp        # End-to-end serial I/O test against a PTY emulator of 9 servos
│   ├── test_kinematics_parity.cpp # 300 FK + 1000 IK cases checked against Python golden data
│   ├── test_controller_mock.cpp   # Full safety state-machine tests with a MockBus
│   └── data/ik_golden.json        # Golden reference vectors produced by Python
├── deploy/
│   ├── 99-lekiwi.rules            # udev rules (/dev/lekiwi symlink, dialout permissions)
│   ├── lekiwi.service             # systemd unit
│   └── install.sh                 # On-board installer (installs to /opt/lekiwi and enables autostart)
└── tools/
    ├── build_pi.sh                # Cross-compile static aarch64 binaries + tests via Zig and bundle the web UI
    ├── deploy_to_pi.sh            # Upload tarball over SCP and run on-board install via SSH/expect
    ├── pi_board_test.py           # Full 21-item board acceptance test suite (unit tests, metrics, APIs, motion, browser)
    ├── pi_browser_test.py         # Verifies 3D UI rendering & STL loading in headless Chrome via CDP
    ├── gen_kinematics_table.py    # Regenerates generated/kinematics_table.hpp from URDF
    └── gen_ik_golden.py           # Regenerates tests/data/ik_golden.json from Python reference kinematics
```

## HTTP API & Frontend Integration

The web UI calls relative API paths, so serving it from the C++ server requires **zero frontend changes**:

| Endpoint | Method | Description |
|---|---|---|
| `/`, `/assets/*`, `/models/*.stl` | GET | Static web files and 3D meshes served from `www/` |
| `/api/health` | GET | Health check returning `{"ok":true}` |
| `/api/state` | GET | Latest state snapshot `{ok, state, bridgeAlive}` |
| `/api/events` | GET | SSE state stream (~10 Hz, drops stale frames under slow clients, periodic heartbeat) |
| `/api/cmd` | POST | JSON command. Returns HTTP 200 `{ok:true}` on success, or HTTP 409 with `error` when rejected |

Supported `cmd` values: `connect`, `disconnect`, `status`, `base` (`x, y, theta ∈ [-1,1]`, `speed: low|medium|high`), `arm` (`name, deg`), `gripper` (`value 0..100`), `arm_home`, `arm_zero`, `arm_torque` (`enable`), `estop` (`active`), `ik_mode` (`enable`), `ee_target` (`pos: [x,y,z]`), `ee_home`, `calib_enter`, `calib_capture_zero`, `calib_joint_zero`, `calib_reset`.

## 1. Cross-Compiling (Build for Raspberry Pi on macOS)

No Docker and no target-board glibc sysroot are required. This project uses **Zig**'s bundled C/C++ cross-compiler to produce static `aarch64-linux-musl` executables.

### 1.1 Install the Zig Toolchain

The default expected location is `tools/toolchains/zig-macos-aarch64-0.14.0/zig`. If `tools/toolchains/` is missing (for example after cloning a fresh repo), download **zig-macos-aarch64-0.14.0** from <https://ziglang.org/download/> and extract it there:

```bash
cd /Users/duino/ws/lekiwi/lekiwi-cpp
mkdir -p tools/toolchains
curl -L https://ziglang.org/download/0.14.0/zig-macos-aarch64-0.14.0.tar.xz -o /tmp/zig.tar.xz
tar xf /tmp/zig.tar.xz -C tools/toolchains
rm /tmp/zig.tar.xz
```

To use a Zig binary at another location, set `ZIG`:

```bash
ZIG=/path/to/zig ./tools/build_pi.sh
```

### 1.2 Build & Package

Make sure `../app/dist` (the built web frontend) exists, or pass `BUILD_WEB=1` to rebuild it first (requires Node/npm):

```bash
cd /Users/duino/ws/lekiwi/lekiwi-cpp
BUILD_WEB=1 ./tools/build_pi.sh      # Use ./tools/build_pi.sh directly when frontend hasn't changed
```

The script:
1. Optionally runs `npm run build` in `../app`;
2. Cross-compiles the static `lekiwi-server` binary and 4 test executables that run directly on the Raspberry Pi CPU;
3. Packages the binaries, web assets (`www/`), udev rule, systemd unit, and `install.sh` into:

```text
build-pi/lekiwi-pi-aarch64.tar.gz
```

## 2. Native Development & Unit Tests (macOS / Linux)

Build and run the C++ test suite locally with any C++20 compiler and CMake:

```bash
cd /Users/duino/ws/lekiwi/lekiwi-cpp
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 6
ctest --test-dir build --output-on-failure
```

The 4 tests cover: protocol framing & CRC, PTY serial I/O (checksum errors and dropped-packet retries), IK parity with Python (`~1e-12` m agreement), and controller watchdog / E-stop / calibration / communication-blackout behavior.

## 3. Deploying to a Raspberry Pi 3B

### Prerequisites
1. The Pi is on the network and reachable via SSH (e.g. `192.168.1.8`), with a user that has `sudo` privileges.
2. The LeKiwi USB-serial adapter is plugged into a USB port on the Pi, and the robot's 12 V power supply is on.
   Verify on the Pi with `lsusb | grep 1a86` and `ls -l /dev/ttyACM* /dev/ttyUSB*`.
3. You have built the package with `./tools/build_pi.sh`.

### Option A: One-Step Deploy Script (from macOS)

The script uploads the tarball, installs your Mac's SSH public key for passwordless administration, and runs the installer under `sudo`:

```bash
cd /Users/duino/ws/lekiwi/lekiwi-cpp
PI_USER=duino PI_PASS=your_password ./tools/deploy_to_pi.sh 192.168.1.8
```

### Option B: Manual SCP + SSH Install (any host OS)

```bash
scp build-pi/lekiwi-pi-aarch64.tar.gz <user>@192.168.1.8:/tmp/
ssh <user>@192.168.1.8
# Run on the Raspberry Pi:
sudo mkdir -p /tmp/lekiwi-pkg
sudo tar xzf /tmp/lekiwi-pi-aarch64.tar.gz -C /tmp/lekiwi-pkg
sudo sh /tmp/lekiwi-pkg/install.sh
```

`install.sh` automatically:
- Installs the binary to `/opt/lekiwi/lekiwi-server`, the web UI and meshes to `/opt/lekiwi/www/`, and board tests to `/opt/lekiwi/tests/`;
- Installs `/etc/udev/rules.d/99-lekiwi.rules` and triggers udev so `/dev/lekiwi` is created;
- Installs and enables `/etc/systemd/system/lekiwi.service` (starts on boot, auto-restarts 3 seconds after a crash), and starts it immediately.

### Verifying the Deployment

From the Pi or any machine on the LAN:

```bash
ssh <user>@192.168.1.8 'systemctl status lekiwi; ls -l /dev/lekiwi; curl -s http://127.0.0.1:8080/api/state'
```

Open the console in a browser:

```text
http://192.168.1.8:8080/
```
(Substitute the Pi's current IP, or use `http://lekiwi.local:8080/` if mDNS works on your network.)

## 4. Running the Full Board Acceptance Suite

After deploying, run the test suite from a Mac. It runs the 4 unit tests **on the Pi's CPU** and exercises real hardware motion, watchdog, E-stop, calibration, service restart/reconnect, and headless Chrome 3D rendering:

```bash
python3 tools/pi_board_test.py --host 192.168.1.8 --user duino --password your_password
```

The final 3D rendering check runs headless Chrome locally on the Mac (via Chrome DevTools Protocol) and requires Chrome plus the Python `websockets` package (`pip install websockets` if missing).

**Safety note:** keep a few centimeters of clear space around the base wheels and keep the area around the arm clear before running motion tests. The script restores positions, resets test calibration, and leaves the robot in a safe operational state when done.

## 5. Calibration (Calib) and First Use

- End-effector dragging and 3D pose display depend on **URDF zero calibration**. Without it, the 3D model's angles may have a constant offset relative to the physical arm (manual single-joint control still works).
- To calibrate (click **标定 Calib** in the top-right of the web UI):
  1. Click **松开出力** (release torque; entering calibration mode stops the base and releases arm torque automatically).
  2. Hand-pose the arm into the reference zero configuration (typically the L-shaped reference pose described by the panel) and hold it steady.
  3. Click **记录零位** (capture zero). The server records the 5 motor positions as URDF zero, saves them to disk, and re-enables torque to hold that reference pose.
  4. Confirm the 3D model aligns with the real arm, then close the calibration dialog. Use single-joint calibration for fine offsets, or **重置标定** (reset calibration) to delete `/opt/lekiwi/urdf_calibration.json` and revert to estimated zero.

## 6. Service Configuration & Maintenance

Default launch command from `deploy/lekiwi.service`:

```text
/opt/lekiwi/lekiwi-server \
  --port /dev/lekiwi --host 0.0.0.0 --http-port 8080 \
  --www-dir /opt/lekiwi/www --config-dir /opt/lekiwi
```

Supported flags:
- `--port <path>`: serial device path. Defaults to the `LEKIWI_PORT` environment variable (set to `/dev/lekiwi` in the service).
- `--http-port <port>`: HTTP port, default `8080`.
- `--host <addr>`: listen address, default `0.0.0.0`.
- `--bus-timeout <ms>`: per-transaction motor read/write timeout, default `30` ms.
- `--config-dir <dir>`: directory where `urdf_calibration.json` is stored, default `/opt/lekiwi`.

Common maintenance commands (run on the Raspberry Pi):

```bash
sudo systemctl restart lekiwi      # Restart service (automatically reconnects all 9 motors)
sudo systemctl stop lekiwi         # Stop service and disable motor torque safely
sudo journalctl -u lekiwi -f       # Follow live logs (transient read warnings / reconnect events)
systemctl is-enabled lekiwi        # Check boot autostart state (enabled)
```
