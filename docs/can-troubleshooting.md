[中文](#can-通信故障排查) | [English](#can-communication-troubleshooting)

# CAN 通信故障排查

先根据失败阶段定位，不要把所有问题都归因于 Zadig 或内核驱动：

| 失败阶段 | 优先检查 |
|----------|----------|
| macOS 报 `usb.core.NoBackendError` | 确认使用当前 SDK 的 `verify_can_mac.sh`，并重新安装 `.[gs_usb]`；SDK 会显式加载 `libusb-package` 内置 dylib，通常无需 Homebrew libusb |
| 找不到 USB 设备 | 适配器供电、USB 线缆/接口、VID:PID；Windows 先检查设备管理器中的当前驱动，不兼容时再考虑 Zadig/WinUSB |
| 无法打开 CAN 总线 | 适配器型号、gs_usb/SocketCAN 后端、波特率、设备是否被其他程序占用 |
| 适配器可发送，但电机扫描无响应 | 机械臂上电、CANH/CANL 接线、120 Ω 终端电阻、1 Mbps 波特率、电机 ID/固件模式 |
| 电机有反馈，但控制不稳定 | 回显帧过滤、控制频率、丢帧/延迟、错误码、供电和机械负载 |

### 1. 先做不使能电机的环境和适配器检查

```bash
python --version
python -m pip --version
python -c "import pinocchio, can; print('Python environment OK')"
python tools/motor_diag.py --check-can
```

Windows 可另行运行 `python tools\verify_can_win.py`。该脚本只验证适配器识别、打开和发送，不会验证电机反馈或控制稳定性。

在 Windows 上，如果验证脚本找不到适配器或报权限错误，先在设备管理器中确认 Galaxea USB2CANFD 适配器及其驱动。驱动不兼容时再考虑用 Zadig 绑定 WinUSB。更换前记录原驱动。

### 2. 检查硬件接线

- CAN 盒（USB-CANFD 适配器）已插入电脑并牢固接触
- CAN 总线两端接线正确、无松动
- 机械臂电源已上电
- CAN 盒的终端电阻正确安装（参见 [CAN 总线配置](../README.md#配置-can-总线socketcan-模式)）

### 3. Linux：检查内核版本并修复

仅当 Linux SocketCAN 路径在完成上述检查后仍无法通信时，再排查内核 `gs_usb` 兼容性。

如果已加载 `gs_usb`、插入 Galaxea USB2CANFD 适配器后仍未出现 CAN 接口，可以手动注册该设备的 USB ID。

```bash
sudo sh -c 'echo "a8fa 8598" > /sys/bus/usb/drivers/gs_usb/new_id' 2>/dev/null || true
ip link show type can
```

查看当前内核版本：

```bash
uname -r
```

- **方案 A**：升级 Linux 内核到 **6.8.0-124** 或更新版本（如果您有其他工作依赖当前内核，建议按照方案 B 操作）
- **方案 B**：按官方文档给内核 / 驱动打补丁 —— 详见 [Galaxea 内核补丁指引](https://galaxea-ai.feishu.cn/docx/XF2ed4pmhoervNxODlfc11Gvnbb?from=from_copylink)

### 4. Linux 单关节诊断

原 J6 示例在本 SDK 的 ±30 rad/s 量程下，速度字段 0x844 / 0x7BB 对应 **±1.004 rad/s**。Kp 为 0，Kd 约 0.5，前馈约 +0.0024 Nm。它不保持位置，也不限定行程。手动切换方向无法保证持续时间、停止或失能。不要复制到其他关节。

在仓库根目录运行，需 Python、python-can 和 numpy。实机使用已配置的 1 Mbps SocketCAN 接口。关节编号从 1 开始，与旧 motor_diag.py 的索引不同。

```bash
python tools/joint_diag.py --motor-a legacy           # 离线演练，不打开 CAN
python tools/joint_diag.py --listen --channel can0    # 仅监听 2 秒
```

先比较 J1–J7 的候选反馈和错误码。监听时其他控制器的报文可能与反馈同形。静默电机可能只按请求应答。所有关节都无响应时先检查总线、供电和适配器。仅一个关节反复异常时，在隔离能源后检查该段接插件、线束、ID 和固件。不要仅凭上电帧或点动未转判定内核或电机损坏。

**主动操作仅供受训人员在受控工装上执行。** 先卸载、机械支撑所有臂段，确保失能也不会掉臂，清空夹爪和运动区，验证独立急停、断电手段及电机通信超时保护。停止 SDK、遥操作及其他发送端。确认电机此前已失能、无残留目标，核实 ID、模式、量程、零位和两侧行程余量。脚本无法自动验证这些条件。任何一项未知都停在监听阶段。

```bash
python tools/joint_diag.py --active --channel can0
```

1. 选择一个关节。J1–J3 需在启动命令后追加已核实的 `--motor-a legacy`（独立 ID 的 FC/FD）或 `--motor-a 7ff`（配置帧）。不要轮流猜测。J4 为 ±10 rad/s，J5–J6 为 ±30 rad/s。J3、J5 已按 SDK 反向。
2. 先选 `d`，逐字确认后只发失能帧。**失能本身可能造成坠落。** MotorA 错误码 0 仅表示未报错。MotorB 0 表示失能，1 表示使能正常。无回复可能是固件不应答。异常时先处理原因。
3. 确有必要再单独选 `+` 或 `-`。J1–J6 要求 MIT，Kp=0、Kd=0.5、目标速度幅值 0.1 rad/s。J7 要求已在模式 4、标定行程 ±2.87 rad，007 使能/失能，307 相对当前位置给出 ±0.01 rad 目标，速度上限 0.1 rad/s，电流比例 2%，正向闭合。脚本不切模式、不清错、不写零位。
4. 确认后检查 300 ms 总线静默，自动执行一次。使能须立即返回有效位置。计划每 5 ms 发一帧，共 20 帧，逐帧等反馈，正常结束发零速或夹爪当前位置，再失能。超过 20 ms 未收到有效反馈、意外流量、故障、距边界不足 0.05 rad、速度超过 0.3 rad/s 或位移超过 0.02 rad 等会中止点动并尝试失能。仅适用于同 ID 逐帧应答的固件。阈值是软件中止条件，无法保证实际最大位移或力矩。
5. 查看收发记录和 Δq，确认停稳及失能后再选下一关节，`q` 退出。小指令可能克服不了静摩擦。保留终端输出供排查。异常运动或失能不确定时立即执行现场急停流程。Ctrl+C 仅尽力失能，断线、进程被杀或调度延迟都可能导致指令持续。

# CAN Communication Troubleshooting

Start by identifying the stage that fails. Do not attribute every failure to Zadig or a kernel driver:

| Failure stage | Check first |
|---------------|-------------|
| macOS reports `usb.core.NoBackendError` | Use the current SDK's `verify_can_mac.sh` and reinstall `.[gs_usb]`; the SDK explicitly loads the dylib bundled by `libusb-package`, so Homebrew libusb is normally unnecessary |
| USB device not found | Adapter power, USB cable/port, and VID:PID; on Windows, inspect the current Device Manager driver before considering Zadig/WinUSB |
| CAN bus cannot be opened | Adapter model, gs_usb/SocketCAN backend, bitrate, and whether another process owns the device |
| Adapter can send, but motor scan gets no response | Arm power, CANH/CANL wiring, 120 Ω termination, 1 Mbps bitrate, motor IDs, and firmware mode |
| Motors reply, but control is unstable | Echo filtering, control frequency, loss/latency, error codes, power supply, and mechanical load |

### 1. Run environment and adapter checks that do not enable motors

```bash
python --version
python -m pip --version
python -c "import pinocchio, can; print('Python environment OK')"
python tools/motor_diag.py --check-can
```

On Windows, also run `python tools\verify_can_win.py`. It checks only adapter discovery, opening, and send submission; it does not verify motor feedback or control-loop stability.

On Windows, check the Galaxea USB2CANFD adapter and its current driver in Device Manager if the check reports a missing device or permission error. Use Zadig to bind WinUSB if the existing driver is incompatible. Record the original driver before changing it.

### 2. Check the wiring

- The USB-CANFD adapter is plugged in and seated firmly
- Both ends of the CAN bus are wired correctly and not loose
- The arm is powered on
- The CAN termination resistor is installed correctly (see [CAN bus setup](../README_EN.md#configure-the-can-bus-socketcan))

### 3. Linux: check the kernel version and fix

Investigate kernel `gs_usb` compatibility only when the Linux SocketCAN path still fails after the checks above.

If no CAN interface appears after loading `gs_usb` and connecting the Galaxea USB2CANFD adapter, register its USB ID manually.

```bash
sudo sh -c 'echo "a8fa 8598" > /sys/bus/usb/drivers/gs_usb/new_id' 2>/dev/null || true
ip link show type can
```

Check your current kernel version:

```bash
uname -r
```

- **Option A**: upgrade the Linux kernel to **6.8.0-124** or newer (if you have other work that depends on the current kernel, prefer Option B)
- **Option B**: patch the kernel / driver as described in the [Galaxea kernel patch guide](https://galaxea-ai.feishu.cn/docx/XF2ed4pmhoervNxODlfc11Gvnbb?from=from_copylink)

### 4. Linux single-joint diagnostics

The former J6 example encodes ±1.004 rad/s at the SDK's ±30 rad/s range. It provides no position hold or travel bound. Do not replay it or substitute other IDs.

Run `python tools/joint_diag.py --motor-a legacy` for an offline preview or `python tools/joint_diag.py --listen --channel can0` for a two-second receive-only summary (python-can, numpy, 1 Mbps SocketCAN). Silence alone does not establish a fault. Commands can resemble replies. The interactive prompts are in Chinese.

Only trained personnel with a supported, unloaded fixture, clear workspace, verified independent emergency stop and motor watchdog should use `--active`. Stop all other senders and verify IDs, calibration, clearance, disabled state and modes first. Disabling can drop the arm. Specify the confirmed J1–3 protocol with `--motor-a legacy` or `--motor-a 7ff`. Select J1–7 and confirm `d` for disable only. MotorA cannot confirm disabled state.

Confirm each optional jog separately with `+` or `-`. J1–6 require MIT (0.1 rad/s magnitude, no gravity compensation). J7 requires calibrated mode 4 (±0.01 rad, 2% current fraction, positive closes). The tool expects immediate same-ID feedback, requests about 100 ms of motion and attempts disable on exit from each jog. Software checks cannot guarantee stopping on communication loss or process failure. Use the physical emergency stop if motion or shutdown is uncertain.
