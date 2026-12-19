"""A1Z 单关节 CAN 诊断。默认离线，实机仅支持 Linux SocketCAN。"""

import argparse
import math
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

import can

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from a1z.motor_drivers.motor_a_driver import MotorA, MotorARanges
from a1z.motor_drivers.motor_b_driver import MotorB, MotorBRanges

# get_robot.py limits in joint coordinates, plus calibrated gripper motor travel.
LIMITS = [None, (-2.094, 2.094), (0, 3.142), (-3.142, 0),
          (-1.484, 1.484), (-1.484, 1.484), (-2.007, 2.007), (-2.87, 2.87)]
NAMES = ["", "MotorA", "MotorA", "MotorA", "4340", "4310", "4310", "夹爪 4310"]
PERIOD = .005
TIMEOUT = .02
# Safe bounded jog presets shared by CLI and Web UI.
JOG_PRESETS = {
    "small": {"label": "微动（默认，约 0.6°）", "speed": .1, "step": .01, "steps": 20, "max_disp": .02, "max_vel": .3, "kd_a": .5},
    "medium": {"label": "中等可见（约 3.5°）", "speed": .25, "step": .06, "steps": 50, "max_disp": .10, "max_vel": .6, "kd_a": 5.0},
    "large": {"label": "较大明显（约 7°）", "speed": .35, "step": .12, "steps": 70, "max_disp": .20, "max_vel": .8, "kd_a": 5.0},
}


class Stop(RuntimeError):
    pass


class Encoder:
    """Capture SDK output without giving the driver access to the real bus."""

    def __init__(self, j, protocol):
        self.j = j
        self.sign = -1 if j in (3, 5) else 1
        if j <= 3:
            ranges = MotorARanges(kp_max=500, kd_max=5, torque_min=-70, torque_max=70)
            self.motor = MotorA(j, self, ranges, use_new_enable_protocol=protocol == "7ff")
        elif j == 4:
            self.motor = MotorB(j, self, MotorBRanges(
                vel_min=-10, vel_max=10, torque_min=-28, torque_max=28))
        else:
            self.motor = MotorB(j, self)
        self.motor.disable()
        self.off = self.frame
        self.motor.enable()
        self.on = self.frame

    def send(self, msg):
        self.frame = msg

    def command(self, q, direction, speed=.1, step=.01, kd=None):
        if self.j == 7:
            # Mode 4 must already be configured. Never write mode/registers.
            self.motor.send_hybrid_command(q + direction * step, speed, .02)
        else:
            gain_kd = .5 if kd is None else kd
            self.motor.send_mit_command(0, self.sign * direction * speed, 0, gain_kd, 0)
        return self.frame

    def decode(self, msg):
        if (not msg.is_rx or msg.is_extended_id or msg.is_remote_frame
                or msg.is_fd or msg.is_error_frame or msg.arbitration_id != self.j
                or msg.dlc != 8 or len(msg.data) != 8):
            return None
        return self.motor.parse_feedback(msg)

    def describe(self, fb):
        state = self.motor.describe_error(fb.error)
        if not getattr(fb, "valid_position", True):
            return state + " 无有效位置"
        temp = fb.temperature if self.j <= 3 else fb.temperature_rotor
        return (f"{state} q={self.sign * fb.position:+.4f} rad "
                f"v={self.sign * fb.velocity:+.3f} rad/s 电机/MOS={temp}/{fb.temperature_mos}°C")


def raw(msg):
    return f"{msg.arbitration_id:03X}#{msg.data.hex().upper()}"


def listen(bus, motors):
    print("正在监听总线 2 秒（只接收、不发送，不会驱动电机）。提示：未收到信号不代表电机一定离线。")
    counts = dict.fromkeys(motors, 0)
    last = {}
    faults = {}
    end = time.monotonic() + 2
    total = 0
    while time.monotonic() < end:
        msg = bus.recv(.02)
        if msg is None:
            continue
        total += 1
        j = msg.arbitration_id
        if j in motors:
            fb = motors[j].decode(msg)
            if fb:
                counts[j] += 1
                last[j] = raw(msg) + " " + motors[j].describe(fb)
                if fb.error not in ((0,) if j <= 3 else (0, 1)):
                    faults[j] = raw(msg) + " " + motors[j].describe(fb)
    print(f"总线共收到 {total} 帧，以下为格式匹配的各关节反馈（供参考）：")
    for j in motors:
        print(f"  J{j} ({NAMES[j]})：{counts[j]} 帧  {last.get(j, '未收到')}")
        if j in faults:
            print("    ⚠ 监听期间出现异常：", faults[j])


def exchange(bus, enc, tx, trace):
    start = time.monotonic()
    stamp = time.time()
    trace.append(("TX尝试", raw(tx)))
    bus.send(tx, timeout=.005)
    remaining = TIMEOUT - (time.monotonic() - start)
    msg = bus.recv(remaining) if remaining > 0 else None
    if msg is None:
        raise Stop("反馈超时，检查供电、线束、ID、协议和应答方式")
    trace.append(("RX", raw(msg)))
    fb = enc.decode(msg)
    if (fb is None or msg.data == tx.data or not stamp <= msg.timestamp <= time.time()
            or time.monotonic() - start > TIMEOUT):
        raise Stop("非预期、回显、陈旧或延迟帧，检查总线占用和反馈格式")
    trace[-1] += (enc.describe(fb),)
    return fb


def check(enc, fb, initial=None, direction=0, max_disp=.02, max_vel=.3, margin=.05):
    if enc.motor.error_is_fault(fb.error) or not getattr(fb, "valid_position", True):
        raise Stop(enc.describe(fb))
    q = fb.position * enc.sign
    low, high = LIMITS[enc.j]
    if not low + margin < q < high - margin:
        raise Stop("接近或超出行程边界")
    if abs(fb.velocity) > (.05 if initial is None else max_vel):
        raise Stop("起始未静止或反馈速度过高")
    if initial is not None and (abs(q - initial) > max_disp or (q - initial) * direction < -.003):
        raise Stop("位移过大或方向相反")
    return q


def _send_motor_a_quiet(bus, enc, tx, trace):
    """MotorA/ENCOS enable and disable frames may not return a type-1 reply."""
    trace.append(("TX尝试", raw(tx)))
    bus.send(tx, timeout=.005)
    time.sleep(.01)
    while (msg := bus.recv(0)) is not None:
        fb = enc.decode(msg)
        trace.append(("RX", raw(msg), enc.describe(fb) if fb else "忽略非反馈帧"))
        if fb and enc.motor.error_is_fault(fb.error):
            raise Stop(enc.describe(fb))


def _disable_motor_a(bus, enc, trace):
    sent_any = False
    for _ in range(2):
        try:
            _send_motor_a_quiet(bus, enc, enc.off, trace)
            sent_any = True
        except (Stop, can.CanError, OSError, KeyboardInterrupt):
            continue
    if not sent_any:
        raise Stop("失能帧发送失败，立即执行现场急停/断电流程")
    trace.append(("结束", "MotorA 失能帧已发送（两次），无使能状态位，请核实机械状态"))


def operate(bus, enc, direction, trace, *, preset="small"):
    cfg = JOG_PRESETS[preset]
    speed, step, steps = cfg["speed"], cfg["step"], cfg["steps"]
    max_disp, max_vel = cfg["max_disp"], cfg["max_vel"]
    kd_a = cfg["kd_a"] if enc.j <= 3 else .5
    margin = max(.05, max_disp + .02)
    is_motor_a = enc.j <= 3
    if bus.recv(.3) is not None:
        raise Stop("总线有流量，未发送。检查其他控制器或主动上报")
    if not direction:
        if is_motor_a:
            _send_motor_a_quiet(bus, enc, enc.off, trace)
            fb = exchange(bus, enc, enc.command(0, 0), trace)
            if enc.motor.error_is_fault(fb.error):
                raise Stop("断力矩探测返回故障 " + enc.describe(fb))
            return "通信正常（" + enc.describe(fb) + "；MotorA 无使能状态位）"
        fb = exchange(bus, enc, enc.off, trace)
        if fb.error:
            raise Stop("失能探测返回异常或仍使能 " + enc.describe(fb))
        return "收到失能反馈"

    try:
        if is_motor_a:
            _send_motor_a_quiet(bus, enc, enc.on, trace)
            enabled_at = time.monotonic()
            q0 = check(enc, exchange(bus, enc, enc.command(0, 0), trace), margin=margin)
        else:
            enabled_at = time.monotonic()
            q0 = check(enc, exchange(bus, enc, enc.on, trace), margin=margin)
        move = enc.command(q0, direction, speed=speed, step=step, kd=kd_a)
        start = time.monotonic()
        if start - enabled_at > TIMEOUT:
            raise Stop("使能反馈过期")
        q = q0
        for i in range(steps):
            due = start + i * PERIOD
            time.sleep(max(0, due - time.monotonic()))
            if time.monotonic() - due >= PERIOD or bus.recv(0) is not None:
                raise Stop("周期超时或有额外帧")
            q = check(enc, exchange(bus, enc, move, trace), q0, direction,
                      max_disp=max_disp, max_vel=max_vel, margin=margin)
        check(enc, exchange(bus, enc, enc.command(q, 0, speed=speed, step=step), trace), q0, direction,
              max_disp=max_disp, max_vel=max_vel, margin=margin)
    finally:
        if is_motor_a:
            _disable_motor_a(bus, enc, trace)
        else:
            # Even an enable send failure can leave the hardware state uncertain.
            for _ in range(3):
                try:
                    fb = exchange(bus, enc, enc.off, trace)
                    if fb.error == 0:
                        trace.append(("结束", "反馈已失能"))
                        break
                except (Stop, can.CanError, OSError, KeyboardInterrupt):
                    continue
            else:
                raise Stop("失能未确认，立即执行现场急停/断电流程")
    delta = q - q0
    result = "观察到同向位移" if delta * direction >= .001 else "未见明确同向位移，勿盲目加大指令"
    return f"{result} Δq={delta:+.4f} rad（{math.degrees(delta):+.2f}°），失能帧已发送"


def menu(bus, args, motors):
    history = {}
    op_map = {"1": "d", "2": "+", "3": "-", "d": "d", "+": "+", "-": "-"}
    op_labels = {
        "d": "仅断力矩测试通信",
        "+": "正向微幅点动",
        "-": "反向微幅点动",
    }
    while True:
        record = "，".join(f"J{k}: {v}" for k, v in sorted(history.items())) or "暂无"
        print(f"\n[第 1 步 / 共 3 步] 请选择要测试的关节（1–6 为机械臂关节，7 为夹爪，q 退出）")
        print(f"本次记录：{record}")
        choice = input("请输入关节编号 > ").strip().lower()
        if choice == "q":
            return
        if choice not in set("1234567"):
            print("输入无效，请输入 1–7 之间的数字，或输入 q 退出。")
            continue
        j = int(choice)
        enc = motors[j]
        if j <= 3 and not args.motor_a:
            print("提示：J1–J3 属于 MotorA，不同批次固件的使能指令不同。")
            print("请先核实电机固件后重新启动，并加上参数：")
            print("  --motor-a legacy   旧版固件（按各电机 ID 发 FC/FD）")
            print("  --motor-a 7ff      新版固件（统一发 0x7FF 配置帧）")
            continue
        mode = (
            "要求夹爪已标定且处于模式 4；正向 = 闭合，反向 = 张开"
            if j == 7
            else "要求电机处于 MIT 模式；方向按 SDK 关节坐标"
        )
        proto_note = ""
        if j <= 3:
            proto_note = "（新版 0x7FF 协议）" if args.motor_a == "7ff" else "（旧版 FC/FD 协议）"
        print(f"\n[第 2 步 / 共 3 步] 已选择 J{j}（{NAMES[j]}）{proto_note}")
        print(f"模式说明：{mode}")
        cfg = JOG_PRESETS[args.jog]
        dur_ms = int(cfg["steps"] * PERIOD * 1000)
        print(f"断力矩/失能报文：{raw(enc.off)}")
        print(f"当前点动档位：{cfg['label']}（速度 {cfg['speed']} rad/s，持续约 {dur_ms} ms，位移上限 {cfg['max_disp']} rad）")
        print("请选择要执行的操作：")
        print("  1) 仅断力矩（失能）测试通信 —— 不主动转动，但无支撑时机械臂可能下垂")
        if j == 7:
            print(f"  2) 闭合方向点动 —— 目标 +{cfg['step']} rad，速度上限 {cfg['speed']} rad/s")
            print(f"  3) 张开方向点动 —— 目标 -{cfg['step']} rad，速度上限 {cfg['speed']} rad/s")
        else:
            print(f"  2) 正向点动 —— 约 {dur_ms} ms，目标速度 {cfg['speed']} rad/s")
            print(f"  3) 反向点动 —— 约 {dur_ms} ms，目标速度 {cfg['speed']} rad/s")
        print("  直接按回车：返回重新选择关节")
        raw_op = input("请输入选项（1/2/3，也兼容 d/+/-）> ").strip().lower()
        if raw_op == "":
            continue
        op = op_map.get(raw_op)
        if op is None:
            print("输入无效，已返回。")
            continue
        direction = {"d": 0, "+": 1, "-": -1}[op]
        print(f"已选操作：{op_labels[op]}")
        if direction:
            print(f"流程预览：发送开启力矩 {raw(enc.on)} → 等待反馈 → 约 {dur_ms} ms 点动 → 停止/保持当前位 → 发送断力矩")
            kd_preview = cfg["kd_a"] if j <= 3 else .5
            print(f"点动报文示例：{raw(enc.command(0, direction, speed=cfg['speed'], step=cfg['step'], kd=kd_preview))}（速度幅值 {cfg['speed']} rad/s，Kd={kd_preview}；夹爪实际报文依当前位置计算）")
        if bus is None:
            print("[第 3 步 / 共 3 步] 离线预览完成：未连接 CAN 总线，未向硬件发送任何指令。")
            continue
        print("\n安全确认（仅限受训人员）：")
        print("  - 已关闭 SDK、遥操作等其他控制程序（独占 CAN 总线）")
        print("  - 已核实电机 ID、工作模式、零位和通信超时保护")
        print("  - 已卸载并机械支撑臂段，夹爪空载，人员远离运动区，急停按钮可用")
        print("  - 本工具没有重力补偿，断力矩或开启力矩都可能导致掉臂或突然运动")
        if input(f"确认以上安全条件并立即执行请输入 y（其他键取消）> ").strip().lower() != "y":
            print("已取消本次操作。")
            continue
        print("[第 3 步 / 共 3 步] 正在检查总线静默并执行，出现异常请立即拍下物理急停…", flush=True)
        trace = []
        try:
            history[j] = operate(bus, enc, direction, trace, preset=args.jog)
        finally:
            for row in trace:
                print(*row, file=sys.stderr)
        print(history[j], "请确认机械臂已停稳且处于安全状态（注意 MotorA 无使能状态位）。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--channel", default="can0", help="Linux SocketCAN 接口名（默认 can0）")
    parser.add_argument(
        "--motor-a",
        choices=["legacy", "7ff"],
        help="J1–J3 电机固件使能协议：legacy=旧版 FC/FD，7ff=新版 0x7FF 配置帧",
    )
    parser.add_argument(
        "--jog",
        choices=list(JOG_PRESETS),
        default="small",
        help="点动幅度档位：small=微动约0.6°（默认），medium=约3.5°，large=约7°",
    )
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--listen", action="store_true", help="只监听 2 秒并汇总，不发送任何指令")
    modes.add_argument("--active", action="store_true", help="允许逐字确认口令后执行单关节测试")
    args = parser.parse_args()
    motors = {j: Encoder(j, args.motor_a) for j in range(1, 8)}
    if not (args.active or args.listen):
        print("当前为【离线预览模式】：不会打开 CAN 总线，仅演示操作流程和将发送的报文。")
        menu(None, args, motors)
        return
    if sys.platform != "linux" or not re.fullmatch(r"can[0-9]+", args.channel):
        parser.error("需要 Linux SocketCAN canN 接口")
    info = subprocess.check_output(["ip", "-details", "link", "show", "dev", args.channel],
                                   text=True)
    print(info)
    if not (re.search(r"\bbitrate 1000000\b", info) and "state ERROR-ACTIVE" in info
            and re.search(r"<[^>]*\bUP\b", info)) or "LOOPBACK" in info:
        parser.error("请检查接口 UP、1 Mbps、ERROR-ACTIVE 及回环设置")
    if args.active and not sys.stdin.isatty():
        parser.error("主动模式需要交互终端")
    with can.Bus(interface="socketcan", channel=args.channel, ignore_config=True,
                 receive_own_messages=False) as bus:
        listen(bus, motors)
        if args.active:
            menu(bus, args, motors)


if __name__ == "__main__":
    for name in ("SIGTERM", "SIGHUP"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), signal.default_int_handler)
    try:
        main()
    except (Stop, can.CanError, OSError, subprocess.SubprocessError, KeyboardInterrupt, EOFError) as exc:
        sys.exit(f"诊断中止 {exc}。实机状态未知时立即急停，核实失能后再排查。")
