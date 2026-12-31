# LeKiwi C++ 控制台（Raspberry Pi 3B 全栈版）

[English Documentation](README.md)

用纯 **C++20** 重写 LeKiwi 机器人控制台后端：串口通信、STS3215 舵机协议、正逆运动学（FK / IK）、安全控制器状态机与 HTTP/SSE 网页服务全部运行在树莓派本机；原 **React + Three.js 3D 控制台网页不做任何改动**，由同一个 C++ 进程托管。

已在 **Raspberry Pi 3 Model B Rev 1.2（1GB 内存，Debian 13 Trixie / aarch64）** 上完成部署与 **21/21 项板卡验收测试**。

## 实测性能与资源占用

- 可执行文件：`lekiwi-server` 全静态链接（`aarch64-linux-musl`），去符号后仅 **约 1.2 MB**，不依赖板卡 glibc 版本。
- 运行内存：RSS 实测 **约 2 MB**（systemd 限制上限 `MemoryMax=256M`）。
- 运行 CPU：空闲/常规控制时实测约 **1.2%～2% 单核占用**，树莓派整机负载约 0.1。
- 网页端：13 个官方 STL 模型共约 15 MB，由树莓派直接提供，局域网内约 3～4 秒完成加载。

## 功能列表（与原 Python 桥接 1:1）

- 底盘：360° 全向移动（前后左右任意方向）、原地转向、慢速/标准/快速三档、**350 ms 指令看门狗自动停轮**。
- 机械臂：5 个关节单关节微调（带安全行程限位）、末端空间拖拽（DLS 阻尼最小二乘 IK，自由 XYZ / 仅水平 XY / 仅升降 Z）、回起点、回初始锚点（`arm_home`）、当前姿态重锚定（`arm_zero`）。
- 夹爪：0～100% 开合控制。
- 标定 Calib：松力矩手摆零位、记录 URDF 零点、单关节微调物理角零偏、重置标定；标定文件原子写入并持久化在 `/opt/lekiwi/urdf_calibration.json`。
- 安全机制：
  - 上力矩前先读取当前位置并预写 `Goal_Position`，防止跳到陈旧目标位置；
  - 瞬时 USB 抖动自动容错，连续 **2 秒**读不到电机反馈才安全断开并关闭力矩；
  - 急停（E-stop）锁存，锁存期间拒绝机械臂动作与 IK 指令并立即停轮；
  - 退出 / SIGINT / SIGTERM 时自动停轮并关闭全部电机力矩。

## 硬件与协议说明

- 电机型号：Feetech STS3215（型号号 `777`），串口波特率 **1,000,000 bps**（8N1）。
- 电机 ID 分配：
  - ID `1～5`：机械臂关节（`arm_shoulder_pan`、`arm_shoulder_lift`、`arm_elbow_flex`、`arm_wrist_flex`、`arm_wrist_roll`）
  - ID `6`：夹爪（`arm_gripper`）
  - ID `7、8、9`：底盘左轮、后轮、右轮（速度模式）
- USB 转接板：沁恒 CH343（USB VID:PID = `1a86:55d3`）。在 Linux（含树莓派 OS）上通常由 `cdc_acm` 驱动识别为 `/dev/ttyACM0`（部分环境为 `/dev/ttyUSB*`）。
- udev 规则（`deploy/99-lekiwi.rules`）匹配上述设备并自动创建软链接 **`/dev/lekiwi`**，因此无论映射成 `ttyACM*` 还是 `ttyUSB*` 服务都能固定找到串口。

## 目录结构

```text
lekiwi-cpp/
├── CMakeLists.txt               # 本机 CMake 构建与测试定义
├── include/lekiwi/              # 头文件：types / serial_port / feetech_bus / kinematics / calibration / controller / http_server
├── src/
│   ├── serial_port_posix.cpp    # POSIX 串口实现（Linux B1000000、macOS IOSSIOSPEED、TIOCEXCL 独占锁）
│   ├── feetech_bus.cpp          # STS3215 协议层：帧校验、符号幅值编解码、SYNC_READ / SYNC_WRITE、超时重试
│   ├── kinematics.cpp           # 纯 C++ URDF 正运动学 FK 与 DLS 逆运动学 IK
│   ├── calibration.cpp          # urdf_calibration.json 读写（.tmp 原子替换）
│   ├── controller.cpp           # 30Hz 控制线程与状态机（看门狗、力矩、IK、急停、标定、容错）
│   ├── http_server.cpp          # cpp-httplib HTTP 接口、SSE 推送与静态文件托管
│   └── main.cpp                 # CLI 参数解析与信号优雅停机
├── generated/
│   └── kinematics_table.hpp     # 由官方 URDF 生成的 5 关节变换表（勿手改，用脚本重新生成）
├── third_party/                 # 单头库：httplib.h (v0.20.0)、nlohmann/json.hpp (v3.11.3)
├── tests/
│   ├── test_feetech_frames.cpp  # 协议帧与寄存器编解码单元测试
│   ├── test_serial_pty.cpp      # PTY 虚拟串口模拟 9 个舵机的真实收发端到端测试
│   ├── test_kinematics_parity.cpp # 300 组 FK + 1000 组 IK 与 Python 黄金数据对拍
│   ├── test_controller_mock.cpp # MockBus 控制器安全状态机全链路测试
│   └── data/ik_golden.json      # Python 参考生成的对拍基准数据
├── deploy/
│   ├── 99-lekiwi.rules          # udev 规则（/dev/lekiwi、dialout 权限）
│   ├── lekiwi.service           # systemd 服务单元
│   └── install.sh               # 板端安装脚本（安装到 /opt/lekiwi 并启用自启）
└── tools/
    ├── build_pi.sh              # Zig 交叉编译 aarch64 静态二进制 + 测试并打包网页
    ├── deploy_to_pi.sh          # 一键上传部署包并通过 SSH/expect 执行板端安装
    ├── pi_board_test.py         # 板端完整验收测试脚本（21 项：单测/资源/API/真机/浏览器）
    ├── pi_browser_test.py       # 用 Chrome CDP 验证网页 13 个 STL 加载与 3D 渲染
    ├── gen_kinematics_table.py  # 从 URDF 重新生成 generated/kinematics_table.hpp
    └── gen_ik_golden.py         # 用 Python 参考运动学生成 tests/data/ik_golden.json
```

## HTTP 接口与前端对接

前端通过相对路径访问 API，因此 C++ 服务与网页同源部署时无需改前端代码：

| 接口 | 方法 | 说明 |
|---|---|---|
| `/` 与 `/assets/*`、`/models/*.stl` | GET | 托管 `www/` 中的前端静态文件与 3D 模型 |
| `/api/health` | GET | 健康检查，返回 `{"ok":true}` |
| `/api/state` | GET | 返回最新一次状态快照 `{ok, state, bridgeAlive}` |
| `/api/events` | GET | SSE 实时状态流（约 10 Hz，自动去慢帧、15 秒内有数据/心跳保活） |
| `/api/cmd` | POST | 下发 JSON 命令，成功返回 HTTP 200 `{ok:true}`，业务拒绝/错误返回 HTTP 409 |

主要 `cmd` 命令：`connect`、`disconnect`、`status`、`base`（`x, y, theta ∈ [-1,1]`，`speed: low|medium|high`）、`arm`（`name, deg`）、`gripper`（`value 0..100`）、`arm_home`、`arm_zero`、`arm_torque`（`enable`）、`estop`（`active`）、`ik_mode`（`enable`）、`ee_target`（`pos: [x,y,z]`）、`ee_home`、`calib_enter`、`calib_capture_zero`、`calib_joint_zero`、`calib_reset`。

## 一、交叉编译（在 macOS 上构建树莓派程序）

工程不依赖 Docker，也不依赖目标板的 glibc 开发环境，使用 **Zig** 内置的 C/C++ 交叉编译工具链直接产出全静态 `aarch64-linux-musl` 二进制。

### 1. 准备 Zig 工具链

默认路径为 `tools/toolchains/zig-macos-aarch64-0.14.0/zig`。若该目录不存在（例如迁移目录后），从 <https://ziglang.org/download/> 下载 **zig-macos-aarch64-0.14.0** 并解压到 `tools/toolchains/`：

```bash
cd /parent/path/lekiwi-cpp
mkdir -p tools/toolchains
curl -L https://ziglang.org/download/0.14.0/zig-macos-aarch64-0.14.0.tar.xz -o /tmp/zig.tar.xz
tar xf /tmp/zig.tar.xz -C tools/toolchains
rm /tmp/zig.tar.xz
```

如果放在其他位置，也可以用环境变量指定：
```bash
ZIG=/path/to/zig ./tools/build_pi.sh
```

### 2. 一键交叉编译与打包

确保前端产物 `../app/dist` 已存在；如果需要同时重新打包前端，加 `BUILD_WEB=1`（需要本机有 Node/npm）：

```bash
cd /Users/duino/ws/lekiwi/lekiwi-cpp
BUILD_WEB=1 ./tools/build_pi.sh      # 前端未变动时直接 ./tools/build_pi.sh 即可
```

脚本会：
1. （可选）在 `../app` 执行 `npm run build` 生成 `app/dist`；
2. 交叉编译出全静态 `lekiwi-server` 以及 4 个可在树莓派 CPU 上直接运行的单测二进制；
3. 把二进制、`app/dist`（复制为 `www/`）、udev 规则、systemd 服务和 `install.sh` 打进：

```text
build-pi/lekiwi-pi-aarch64.tar.gz
```

## 二、本机开发与单元测试（可选，macOS / Linux）

使用任意支持 C++20 的编译器和 CMake 在本机验证代码：

```bash
cd /Users/duino/ws/lekiwi/lekiwi-cpp
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 6
ctest --test-dir build --output-on-failure
```

4 个测试覆盖：协议帧编码与 CRC、PTY 模拟舵机收发（含 CRC 错包/超时重试）、IK 与 Python 参考对拍（误差在 `1e-12` 米级）、控制器看门狗/急停/标定/断线保护状态机。

## 三、部署到树莓派 3B

### 前提条件
1. 树莓派已联网并能通过 SSH 访问（例如 `192.168.1.8`），有 `sudo` 权限。
2. LeKiwi 的 USB 串口转接板已插到树莓派 USB 口，机器人 12V 电源已开启。
   可在树莓派上检查：`lsusb | grep 1a86` 和 `ls -l /dev/ttyACM* /dev/ttyUSB*`。
3. 已执行 `./tools/build_pi.sh` 生成 `build-pi/lekiwi-pi-aarch64.tar.gz`。

### 方式 A：用部署脚本一键安装（macOS）

脚本会把部署包传到树莓派、写入本机 SSH 公钥方便后续免密运维，并通过 `sudo` 执行安装：

```bash
cd /Users/duino/ws/lekiwi/lekiwi-cpp
PI_USER=duino PI_PASS=你的密码 ./tools/deploy_to_pi.sh 192.168.1.8
```

### 方式 B：手动 scp + ssh 安装（任何系统）

```bash
scp build-pi/lekiwi-pi-aarch64.tar.gz <用户>@192.168.1.8:/tmp/
ssh <用户>@192.168.1.8
# 以下命令在树莓派上执行：
sudo mkdir -p /tmp/lekiwi-pkg
sudo tar xzf /tmp/lekiwi-pi-aarch64.tar.gz -C /tmp/lekiwi-pkg
sudo sh /tmp/lekiwi-pkg/install.sh
```

`install.sh` 会自动完成：
- 安装可执行文件到 `/opt/lekiwi/lekiwi-server`，网页与模型到 `/opt/lekiwi/www/`，板载测试程序到 `/opt/lekiwi/tests/`；
- 写入 `/etc/udev/rules.d/99-lekiwi.rules` 并触发 udev 生成 `/dev/lekiwi`；
- 写入并启用 `/etc/systemd/system/lekiwi.service`（开机自启、异常退出 3 秒自动重启），立即启动服务。

### 验证部署结果

在树莓派或局域网任意电脑上执行：

```bash
ssh <用户>@192.168.1.8 'systemctl status lekiwi; ls -l /dev/lekiwi; curl -s http://127.0.0.1:8080/api/state'
```

浏览器打开控制台：

```text
http://192.168.1.8:8080/
```
（如果树莓派 IP 变了，用 `http://<树莓派IP>:8080/` 或 `http://lekiwi.local:8080/` 访问。）

## 四、在树莓派上运行完整验收测试

部署完成后，在 Mac 上运行（会自动在树莓派 CPU 上执行 4 个单测，并做真机小幅动作、急停、标定、重启重连与无头 Chrome 网页渲染测试）：

```bash
python3 tools/pi_board_test.py --host 192.168.1.8 --user duino --password 你的密码
```

其中最后一项网页 3D 渲染验证在 Mac 本机运行无头 Chrome（通过 CDP 协议驱动），要求本机装有 Chrome 且 Python 环境有 `websockets` 包（缺的话执行 `pip install websockets`）。

注意：真机测试前请给底盘周围留出几厘米空间、保证机械臂周围无障碍。测试结束会自动恢复原位、重置测试标定并保持安全运行状态。

## 五、标定（Calib）与首次使用

- 机械臂末端拖拽与 3D 模型显示依赖 **URDF 零位标定**。若未标定，页面底部 3D 模型角度可能与真机实际姿态存在固定偏差（不影响单关节微调本身）。
- 标定步骤（在网页右上角点 **标定 Calib**）：
  1. 点击「松开出力」（或进入标定模式会自动松力矩并停轮）；
  2. 用手把机械臂摆到参考零位（通常为大臂水平、小臂竖直下垂或按面板提示的 L 形参考位，保持姿态稳定）；
  3. 点击「记录零位」，程序会把当前 5 个电机原始位置记为 URDF 零点、写盘并重新上力矩保持该姿态；
  4. 观察 3D 模型与真机角度一致后退出标定界面即可。若需微调单个关节零位可用单关节标定项；「重置标定」会删除 `/opt/lekiwi/urdf_calibration.json` 并恢复估算值。

## 六、服务配置与常用维护

systemd 服务默认启动参数（见 `deploy/lekiwi.service`）：

```text
/opt/lekiwi/lekiwi-server \
  --port /dev/lekiwi --host 0.0.0.0 --http-port 8080 \
  --www-dir /opt/lekiwi/www --config-dir /opt/lekiwi
```

可用参数：
- `--port <串口路径>`：默认读取环境变量 `LEKIWI_PORT`（服务里设为 `/dev/lekiwi`）；
- `--http-port <端口>`：网页端口，默认 `8080`；
- `--host <监听地址>`：默认 `0.0.0.0`；
- `--bus-timeout <毫秒>`：单次电机读写超时，默认 `30` ms；
- `--config-dir <目录>`：标定文件保存目录，默认 `/opt/lekiwi`。

常用运维命令（在树莓派上执行）：

```bash
sudo systemctl restart lekiwi      # 重启服务（会自动重新连接 9 个电机）
sudo systemctl stop lekiwi         # 停止服务并自动关闭电机力矩
sudo journalctl -u lekiwi -f       # 查看实时日志（瞬时读警告/重连信息）
systemctl is-enabled lekiwi        # 检查开机自启状态（enabled）
```
