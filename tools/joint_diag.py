"""A1Z 单关节 CAN 诊断。默认离线，实机仅支持 Linux SocketCAN。"""

import argparse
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

    def command(self, q, direction):
        if self.j == 7:
            # Mode 4 must already be configured. Never write mode/registers.
            self.motor.send_hybrid_command(q + direction * .01, .1, .02)
        else:
            self.motor.send_mit_command(0, self.sign * direction * .1, 0, .5, 0)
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
    print("监听 2 秒，不发送指令。未见反馈不能判定离线。")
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
    print(f"总线共 {total} 帧，以下仅为格式匹配的候选反馈")
    for j in motors:
        print(f"J{j} {NAMES[j]} {counts[j]} 帧", last.get(j, "未见"))
        if j in faults:
            print("  期间异常", faults[j])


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


def check(enc, fb, initial=None, direction=0):
    if enc.motor.error_is_fault(fb.error) or not getattr(fb, "valid_position", True):
        raise Stop(enc.describe(fb))
    q = fb.position * enc.sign
    low, high = LIMITS[enc.j]
    if not low + .05 < q < high - .05:
        raise Stop("接近或超出行程边界")
    if abs(fb.velocity) > (.05 if initial is None else .3):
        raise Stop("起始未静止或反馈速度过高")
    if initial is not None and (abs(q - initial) > .02 or (q - initial) * direction < -.003):
        raise Stop("位移过大或方向相反")
    return q


def operate(bus, enc, direction, trace):
    if bus.recv(.3) is not None:
        raise Stop("总线有流量，未发送。检查其他控制器或主动上报")
    if not direction:
        fb = exchange(bus, enc, enc.off, trace)
        if fb.error:
            raise Stop("失能探测返回异常或仍使能 " + enc.describe(fb))
        return "收到失能反馈" if enc.j > 3 else "收到无错误报告，MotorA 无使能状态位"

    try:
        enabled_at = time.monotonic()
        q0 = check(enc, exchange(bus, enc, enc.on, trace))
        move = enc.command(q0, direction)
        start = time.monotonic()
        if start - enabled_at > TIMEOUT:
            raise Stop("使能反馈过期")
        q = q0
        for i in range(20):
            due = start + i * PERIOD
            time.sleep(max(0, due - time.monotonic()))
            if time.monotonic() - due >= PERIOD or bus.recv(0) is not None:
                raise Stop("周期超时或有额外帧")
            q = check(enc, exchange(bus, enc, move, trace), q0, direction)
        check(enc, exchange(bus, enc, enc.command(q, 0), trace), q0, direction)
    finally:
        # Even an enable send failure can leave the hardware state uncertain.
        for _ in range(3):
            try:
                fb = exchange(bus, enc, enc.off, trace)
                if fb.error == 0:
                    trace.append(("结束", "MotorA 无错误报告，失能状态未知" if enc.j <= 3 else "反馈已失能"))
                    break
            except (Stop, can.CanError, OSError, KeyboardInterrupt):
                continue
        else:
            raise Stop("失能未确认，立即执行现场急停/断电流程")
    delta = q - q0
    result = "观察到同向位移" if delta * direction >= .001 else "未见明确同向位移，勿加大指令"
    return f"{result} Δq={delta:+.4f} rad，失能帧已发送"


def menu(bus, args, motors):
    history = {}
    while True:
        print("\n[1/3] 选择单关节 1–6 或 7 夹爪，q 退出。记录", history)
        choice = input("关节 > ").strip().lower()
        if choice == "q":
            return
        if choice not in set("1234567"):
            continue
        j = int(choice)
        enc = motors[j]
        if j <= 3 and not args.motor_a:
            print("请先核实固件，再指定 --motor-a legacy 或 --motor-a 7ff")
            continue
        mode = "要求夹爪已标定且处于 Mode 4，+闭合 / -张开" if j == 7 else "MIT，方向按 SDK 关节坐标"
        print(f"[2/3] J{j} {NAMES[j]} {mode}，失能 {raw(enc.off)}")
        op = input("d 仅失能探测（可能掉臂） / + 或 - 单次点动 / 回车返回 > ").strip()
        if op not in ("d", "+", "-"):
            continue
        direction = {"d": 0, "+": 1, "-": -1}[op]
        if direction:
            print("使能", raw(enc.on), "→ 等待反馈 → 约100ms点动 → 零速/夹爪当前位置 → 失能")
            print("目标速度幅值 0.1 rad/s，点动", raw(enc.command(0, direction)), "（夹爪仅示例，实际依当前位置）")
        if bus is None:
            print("[3/3] 离线预览完成，未连接 CAN，未验证应答。")
            continue
        print("仅限受训人员。已独占总线、核实 ID/模式/零位和通信看门狗，卸载并机械支撑各段，")
        print("夹爪空载、人员远离运动区、急停可用。无重力补偿，可能突然运动或掉臂。")
        token = f"{args.channel} J{j} {op}"
        if direction:
            token += " MODE4" if j == 7 else " MIT"
        if input(f"确认以上条件并执行请输入 {token} > ") != token:
            print("已取消")
            continue
        print("[3/3] 检查总线并执行，异常立即物理急停。", flush=True)
        trace = []
        try:
            history[j] = operate(bus, enc, direction, trace)
        finally:
            for row in trace:
                print(*row, file=sys.stderr)
        print(history[j], "请核实已停稳和失能，MotorA 无使能状态位。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--channel", default="can0")
    parser.add_argument("--motor-a", choices=["legacy", "7ff"], help="J1–3 使能协议")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--listen", action="store_true", help="只收帧并汇总")
    modes.add_argument("--active", action="store_true", help="允许确认后单关节发帧")
    args = parser.parse_args()
    motors = {j: Encoder(j, args.motor_a) for j in range(1, 8)}
    if not (args.active or args.listen):
        print("离线预览，不打开总线")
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
