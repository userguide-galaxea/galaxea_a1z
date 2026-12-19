"""A1Z 单关节 CAN 诊断 Web 工具（零额外依赖，仅监听本机回环地址）。

复用 tools/joint_diag.py 的编码器、安全检查和单关节操作逻辑。
默认离线预览，实机模式仅支持 Linux SocketCAN（1 Mbps）。
"""

import argparse
import html
import json
import re
import secrets
import subprocess
import sys
import threading
import time
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

import can

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools import joint_diag as diag


MOTOR_A_KT = 2.8


def probe_joint(bus, joint: int, protocol: str | None, timeout: float = 0.5) -> dict:
    """Probe a single joint matching motor_diag.py --probe, then always disable."""
    if joint <= 3 and protocol not in ("legacy", "7ff"):
        return {
            "joint": joint,
            "name": diag.NAMES[joint],
            "online": False,
            "error": "未选择 J1–J3 固件协议（legacy / 7ff）",
            "skipped": True,
        }
    enc = diag.Encoder(joint, protocol)
    # Drain stale buffered frames before sending probe.
    while bus.recv(0.0) is not None:
        pass
    t_send = time.monotonic()
    response = None
    fb = None
    err_msg = None
    try:
        bus.send(enc.on, timeout=0.005)
        if joint <= 3:
            # MotorA/ENCOS requires a MIT zero probe frame after enable to respond.
            time.sleep(0.01)
            bus.send(enc.command(0, 0), timeout=0.005)
        deadline = time.monotonic() + timeout
        while (remaining := deadline - time.monotonic()) > 0:
            msg = bus.recv(min(0.02, remaining))
            if msg is None:
                continue
            parsed = enc.decode(msg)
            if parsed is not None:
                response = msg
                fb = parsed
                break
    except (can.CanError, OSError) as exc:
        err_msg = str(exc) or exc.__class__.__name__
    finally:
        for _ in range(2):
            try:
                bus.send(enc.off, timeout=0.005)
                time.sleep(0.01)
            except (can.CanError, OSError):
                pass
        while bus.recv(0.0) is not None:
            pass

    if err_msg is not None:
        return {
            "joint": joint,
            "name": diag.NAMES[joint],
            "online": False,
            "error": f"发送失败：{err_msg}",
        }
    if response is None or fb is None:
        return {
            "joint": joint,
            "name": diag.NAMES[joint],
            "online": False,
            "elapsed_ms": round((time.monotonic() - t_send) * 1000, 1),
            "error": "未收到反馈（检查供电、线束、ID、协议或模式）",
        }

    elapsed_ms = round((time.monotonic() - t_send) * 1000, 1)
    valid_pos = getattr(fb, "valid_position", True)
    is_fault = enc.motor.error_is_fault(fb.error)
    if joint <= 3:
        temp_motor = fb.temperature if valid_pos else None
        current = round(fb.current, 3) if valid_pos else None
        effort = round(fb.current * MOTOR_A_KT, 3) if valid_pos else None
    else:
        temp_motor = fb.temperature_rotor if valid_pos else None
        current = None
        effort = round(fb.torque, 3) if valid_pos else None
    return {
        "joint": joint,
        "name": diag.NAMES[joint],
        "online": True,
        "elapsed_ms": elapsed_ms,
        "raw": diag.raw(response),
        "error_code": int(fb.error),
        "state": enc.motor.describe_error(fb.error),
        "is_fault": is_fault,
        "valid_position": valid_pos,
        "position_rad": round(enc.sign * fb.position, 4) if valid_pos else None,
        "position_deg": round(enc.sign * fb.position * 57.2957795, 2) if valid_pos else None,
        "velocity": round(enc.sign * fb.velocity, 3) if valid_pos else None,
        "current": current,
        "effort": effort,
        "temp_motor": temp_motor,
        "temp_mos": fb.temperature_mos if valid_pos else None,
    }


def preview_joint(joint: int, protocol: str | None, op: str, jog: str = "small") -> dict:
    """Build frame preview without touching any CAN bus."""
    if joint <= 3 and protocol not in ("legacy", "7ff"):
        raise ValueError("J1–J3 需要先核实固件并选择 legacy 或 7ff 协议")
    if jog not in diag.JOG_PRESETS:
        raise ValueError("点动档位无效")
    cfg = diag.JOG_PRESETS[jog]
    dur_ms = int(cfg["steps"] * diag.PERIOD * 1000)
    enc = diag.Encoder(joint, protocol)
    direction = {"d": 0, "+": 1, "-": -1}[op]
    low, high = diag.LIMITS[joint]
    kd_preview = cfg["kd_a"] if joint <= 3 else .5
    data = {
        "joint": joint,
        "name": diag.NAMES[joint],
        "op": op,
        "jog": jog,
        "jog_label": cfg["label"],
        "duration_ms": dur_ms,
        "speed": cfg["speed"],
        "step": cfg["step"],
        "kd": kd_preview,
        "max_disp": cfg["max_disp"],
        "direction": direction,
        "protocol": protocol if joint <= 3 else "dm",
        "limits": [low, high],
        "sign": enc.sign,
        "off_frame": diag.raw(enc.off),
        "on_frame": diag.raw(enc.on),
        "cmd_frame": diag.raw(enc.command(0, direction, speed=cfg["speed"], step=cfg["step"], kd=kd_preview)) if direction else None,
        "mode_note": (
            f"要求夹爪已标定且处于模式 4；正向 = 闭合，反向 = 张开；相对目标 ±{cfg['step']} rad，限速 {cfg['speed']} rad/s（预览按位置 0 计算）"
            if joint == 7
            else f"MIT 速度阻尼模式（Kp=0，Kd={kd_preview}）；速度 {cfg['speed']} rad/s、约 {dur_ms} ms，位移上限 {cfg['max_disp']} rad（J1–J3 无重力补偿）"
        ),
    }
    return data


def _check_socketcan(channel: str) -> str:
    if sys.platform != "linux" or not re.fullmatch(r"can[0-9]+", channel):
        raise ValueError("实机模式需要 Linux SocketCAN canN 接口")
    info = subprocess.check_output(["ip", "-details", "link", "show", "dev", channel], text=True)
    if (
        not (
            re.search(r"\bbitrate 1000000\b", info)
            and "state ERROR-ACTIVE" in info
            and re.search(r"<[^>]*\bUP\b", info)
        )
        or "LOOPBACK" in info
    ):
        raise ValueError("请检查接口 UP、1 Mbps、ERROR-ACTIVE 及非回环设置")
    return info


class DiagService:
    """Thread-safe controller wrapping joint_diag operations."""

    def __init__(self, mode: str, channel: str, motor_a: str | None, bus=None, can_info: str = ""):
        self.mode = mode  # "offline" | "active"
        self.channel = channel
        self.motor_a = motor_a
        self.bus = bus
        self.can_info = can_info
        self.lock = threading.Lock()
        self.history: dict[int, dict] = {}
        self.probe_results: dict[int, dict] = {}
        self.csrf_token = secrets.token_urlsafe(24)

    def status(self) -> dict:
        return {
            "mode": self.mode,
            "channel": self.channel,
            "motor_a": self.motor_a,
            "can_info": self.can_info,
            "probe_results": self.probe_results,
            "jog_presets": [
                {"key": k, "label": v["label"], "speed": v["speed"], "step": v["step"],
                 "duration_ms": int(v["steps"] * diag.PERIOD * 1000), "max_disp": v["max_disp"]}
                for k, v in diag.JOG_PRESETS.items()
            ],
            "joints": [
                {
                    "joint": j,
                    "name": diag.NAMES[j],
                    "limits": list(diag.LIMITS[j]),
                    "sign": -1 if j in (3, 5) else 1,
                    "needs_protocol": j <= 3,
                    "last_result": self.history.get(j),
                }
                for j in range(1, 8)
            ],
        }

    def set_protocol(self, protocol: str | None) -> dict:
        if protocol in ("", None):
            protocol = None
        elif protocol not in ("legacy", "7ff"):
            raise ValueError("MotorA 协议只能是 legacy 或 7ff")
        with self.lock:
            self.motor_a = protocol
        return {"motor_a": self.motor_a}

    def preview(self, joint: int, op: str, jog: str = "small") -> dict:
        self._validate_joint_op(joint, op)
        return preview_joint(joint, self.motor_a, op, jog=jog)

    def probe(self, joints: list[int] | None, safety_ack: bool) -> dict:
        if self.mode != "active" or self.bus is None:
            raise RuntimeError("当前为离线预览模式，探测会发送使能帧，请改用 --active 启动")
        if not safety_ack:
            raise ValueError("请先勾选安全确认")
        if joints is None:
            target = list(range(1, 8))
        else:
            if not isinstance(joints, list) or not joints:
                raise ValueError("请选择至少一个关节")
            for j in joints:
                if isinstance(j, bool) or not isinstance(j, int) or j not in range(1, 8):
                    raise ValueError("关节编号必须是 1–7")
            target = joints
        if not self.lock.acquire(blocking=False):
            raise RuntimeError("总线忙，请等待当前操作结束")
        results = []
        try:
            for j in target:
                res = probe_joint(self.bus, j, self.motor_a)
                self.probe_results[j] = res
                results.append(res)
            return {
                "timestamp": time.strftime("%H:%M:%S"),
                "results": results,
                "probe_results": self.probe_results,
            }
        finally:
            self.lock.release()

    def execute(self, joint: int, op: str, safety_ack: bool, jog: str = "small") -> dict:
        self._validate_joint_op(joint, op)
        if jog not in diag.JOG_PRESETS:
            raise ValueError("点动档位无效")
        if self.mode != "active" or self.bus is None:
            raise RuntimeError("当前未启用 --active 主动模式，禁止发帧")
        if not safety_ack:
            raise ValueError("请先勾选安全确认")
        if joint <= 3 and self.motor_a not in ("legacy", "7ff"):
            raise ValueError("J1–J3 必须先指定已核实的 --motor-a 协议")
        if not self.lock.acquire(blocking=False):
            raise RuntimeError("总线忙，请等待当前操作结束")
        trace = []
        direction = {"d": 0, "+": 1, "-": -1}[op]
        enc = diag.Encoder(joint, self.motor_a)
        ok = False
        error_msg = None
        summary = ""
        try:
            summary = diag.operate(self.bus, enc, direction, trace, preset=jog)
            ok = True
        except (diag.Stop, can.CanError, OSError, KeyboardInterrupt) as exc:
            error_msg = str(exc) or exc.__class__.__name__
            summary = f"诊断中止：{error_msg}。实机状态未知时立即急停，核实失能后再排查。"
        finally:
            record = {
                "ok": ok,
                "op": op,
                "summary": summary,
                "error": error_msg,
                "timestamp": time.strftime("%H:%M:%S"),
            }
            self.history[joint] = record
            self.lock.release()
        return {
            "ok": ok,
            "joint": joint,
            "op": op,
            "summary": summary,
            "error": error_msg,
            "trace": [list(row) for row in trace],
            "history": record,
        }

    @staticmethod
    def _validate_joint_op(joint: int, op: str) -> None:
        if not isinstance(joint, int) or joint not in range(1, 8):
            raise ValueError("关节编号必须是 1–7")
        if op not in ("d", "+", "-"):
            raise ValueError("操作只能是 d / + / -")


HTML_PAGE = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>A1Z 单关节 CAN 诊断</title>
<style>
  :root {
    --bg: #f4f6f9; --card: #ffffff; --border: #dde3ea; --text: #18222f;
    --muted: #5f6e80; --accent: #1d64f2; --accent-soft: #eaf1ff;
    --ok: #137a4b; --ok-soft: #e6f6ee; --warn: #9a6700; --warn-soft: #fff6df;
    --err: #b42318; --err-soft: #fdecea; --mono: ui-monospace, SFMono-Regular, Menlo, monospace;
  }
  * { box-sizing: border-box; }
  body { margin: 0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif; background: var(--bg); color: var(--text); }
  header { background: var(--card); border-bottom: 1px solid var(--border); padding: 14px 20px; display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between; gap: 12px; }
  .title-wrap { display: flex; align-items: center; gap: 10px; }
  h1 { margin: 0; font-size: 18px; }
  .badge { display: inline-flex; align-items: center; padding: 3px 10px; border-radius: 999px; font-size: 12px; font-weight: 600; }
  .badge.offline { background: #eef1f5; color: #3c4a5c; }
  .badge.listen { background: var(--accent-soft); color: var(--accent); }
  .badge.active { background: var(--err-soft); color: var(--err); }
  .badge.ok { background: var(--ok-soft); color: var(--ok); }
  .badge.warn { background: var(--warn-soft); color: var(--warn); }
  .header-controls { display: flex; flex-wrap: wrap; align-items: center; gap: 10px; font-size: 13px; color: var(--muted); }
  select, input[type="text"] { font: inherit; padding: 6px 10px; border: 1px solid var(--border); border-radius: 8px; background: #fff; color: var(--text); }
  main { max-width: 1120px; margin: 18px auto; padding: 0 16px 32px; display: grid; gap: 16px; }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 12px; padding: 16px 18px; }
  .card-head { display: flex; align-items: center; justify-content: space-between; gap: 10px; margin-bottom: 12px; }
  h2 { margin: 0; font-size: 15px; }
  .muted { color: var(--muted); font-size: 13px; }
  .mono { font-family: var(--mono); }
  button { font: inherit; font-weight: 600; font-size: 13px; padding: 7px 14px; border-radius: 8px; border: 1px solid var(--border); background: #fff; color: var(--text); cursor: pointer; }
  button:hover:not(:disabled) { background: #f3f6fa; }
  button:disabled { opacity: 0.45; cursor: not-allowed; }
  button.primary { background: var(--accent); color: #fff; border-color: var(--accent); }
  button.primary:hover:not(:disabled) { background: #1654d1; }
  button.danger { background: var(--err); color: #fff; border-color: var(--err); }
  button.danger:hover:not(:disabled) { background: #961c13; }
  .joints-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(135px, 1fr)); gap: 10px; }
  .joint-btn { text-align: left; padding: 10px 12px; border-radius: 10px; border: 1px solid var(--border); background: #fff; display: flex; flex-direction: column; gap: 4px; }
  .joint-btn.selected { border-color: var(--accent); background: var(--accent-soft); }
  .joint-btn .jid { font-weight: 700; font-size: 14px; }
  .joint-btn .jname { font-size: 12px; color: var(--muted); }
  .joint-btn .jlast { font-size: 11px; margin-top: 2px; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .split { display: grid; grid-template-columns: 1fr 1fr; gap: 16px; }
  @media (max-width: 820px) { .split { grid-template-columns: 1fr; } }
  .op-row { display: flex; gap: 8px; flex-wrap: wrap; margin: 10px 0 12px; }
  .op-btn.selected { border-color: var(--accent); background: var(--accent-soft); color: var(--accent); }
  .frames { background: #f7f9fc; border: 1px solid var(--border); border-radius: 8px; padding: 10px 12px; font-size: 12.5px; display: grid; gap: 6px; }
  .frame-row { display: flex; justify-content: space-between; gap: 12px; }
  .safety-box { margin-top: 12px; background: var(--warn-soft); border: 1px solid #f0d799; border-radius: 8px; padding: 12px; font-size: 13px; }
  .safety-box label { display: flex; gap: 8px; align-items: flex-start; cursor: pointer; line-height: 1.45; }
  .confirm-row { display: flex; gap: 8px; flex-wrap: wrap; margin-top: 10px; align-items: center; }
  .confirm-row input { flex: 1; min-width: 190px; }
  .alert { padding: 10px 12px; border-radius: 8px; font-size: 13px; margin-top: 10px; }
  .alert.ok { background: var(--ok-soft); color: var(--ok); border: 1px solid #bce4ce; }
  .alert.err { background: var(--err-soft); color: var(--err); border: 1px solid #f3c4bf; }
  .alert.info { background: var(--accent-soft); color: var(--accent); border: 1px solid #c5dafd; }
  table { width: 100%; border-collapse: collapse; font-size: 12.5px; }
  th, td { padding: 7px 8px; border-bottom: 1px solid var(--border); text-align: left; vertical-align: top; }
  th { color: var(--muted); font-weight: 600; background: #f9fafc; }
  .trace-wrap { max-height: 300px; overflow: auto; border: 1px solid var(--border); border-radius: 8px; }
  details { margin-top: 8px; font-size: 12px; color: var(--muted); }
  pre { background: #f7f9fc; border: 1px solid var(--border); border-radius: 8px; padding: 10px; overflow: auto; margin: 6px 0 0; }
</style>
</head>
<body>
<header>
  <div class="title-wrap">
    <h1>A1Z 单关节 CAN 诊断</h1>
    <span id="modeBadge" class="badge offline">离线预览</span>
  </div>
  <div class="header-controls">
    <span>CAN 接口：<strong id="channelLabel" class="mono">-</strong></span>
    <label>J1–J3 电机固件协议：
      <select id="protocolSelect">
        <option value="">未选择（仅 J4–J7 可用）</option>
        <option value="legacy">旧版固件（legacy · FC/FD）</option>
        <option value="7ff">新版固件（0x7FF 配置帧）</option>
      </select>
    </label>
  </div>
</header>

<main>
  <section class="card">
    <div class="card-head">
      <div>
        <h2>第 1 步：逐关节探测（Probe）</h2>
        <div class="muted" id="probeMeta">向关节发送使能帧（J1–J3 自动补发 MIT 零指令探测帧）并解析回包，完成后自动发送失能帧。</div>
      </div>
      <div style="display:flex;gap:8px;align-items:center;flex-wrap:wrap">
        <button id="probeAllBtn" class="primary" disabled>探测全部（J1–J7）</button>
      </div>
    </div>
    <div class="safety-box" id="sharedSafetyBox" style="margin-top:0;margin-bottom:12px">
      <label>
        <input type="checkbox" id="safetyAck">
        <span>安全确认（仅限受训人员）：探测和点动都会使能电机；已独占总线、卸载并机械支撑臂段，夹爪空载、人员远离运动区、急停可用。勾选一次后可直接使用探测和单关节测试。</span>
      </label>
    </div>
    <div style="overflow:auto">
      <table>
        <thead>
          <tr>
            <th>关节</th><th>类型</th><th>状态</th><th>耗时</th><th>位置</th><th>速度</th><th>电流/扭矩</th><th>温度(电机/MOS)</th><th>原始报文</th><th>操作</th>
          </tr>
        </thead>
        <tbody id="probeBody"></tbody>
      </table>
    </div>
    <details id="canInfoDetails" style="display:none">
      <summary>查看 SocketCAN 接口详情</summary>
      <pre id="canInfoPre" class="mono"></pre>
    </details>
  </section>

  <section class="card">
    <div class="card-head">
      <div>
        <h2>第 2 步：选择要测试的关节</h2>
        <div class="muted">1–6 为机械臂关节，7 为夹爪；J3、J5 方向已按 SDK 反向。</div>
      </div>
    </div>
    <div id="jointsGrid" class="joints-grid"></div>
  </section>

  <div class="split">
    <section class="card">
      <h2 id="opTitle">第 3 步：选择测试动作并预览报文</h2>
      <div class="op-row">
        <button class="op-btn selected" data-op="d">仅断力矩测试通信</button>
        <button class="op-btn" data-op="+" id="opPlusBtn">正向微幅点动</button>
        <button class="op-btn" data-op="-" id="opMinusBtn">反向微幅点动</button>
      </div>
      <div style="display:flex;align-items:center;gap:8px;flex-wrap:wrap;margin-bottom:10px;font-size:13px">
        <label for="jogSelect" class="muted">点动幅度：</label>
        <select id="jogSelect">
          <option value="small">微动（默认，约 0.6°）</option>
          <option value="medium">中等可见（约 3.5°）</option>
          <option value="large">较大明显（约 7°）</option>
        </select>
      </div>
      <div class="muted" id="opSafetyTip" style="margin-bottom:8px">提示：断力矩（失能）本身不驱动电机，但如果臂段没有支撑，可能会因自重下垂。</div>
      <div id="opAlert"></div>
      <div id="frameBox" class="frames mono"></div>
      <div id="activePanel" style="margin-top:12px;display:none">
        <div class="confirm-row" style="margin-top:0">
          <button id="execBtn" class="danger" disabled>执行单次测试</button>
          <span class="muted">需先在第 1 步勾选安全确认</span>
        </div>
      </div>
      <div id="offlineHint" class="alert info" style="display:none">
        当前是<strong>离线预览模式</strong>：只演练流程和展示将要发送的报文，不会打开 CAN 或发送给真实硬件。连接实机时请改用 <span class="mono">--active</span> 启动。
      </div>
    </section>

    <section class="card">
      <div class="card-head">
        <h2>第 4 步：执行结果与收发记录</h2>
        <span id="traceTime" class="muted"></span>
      </div>
      <div id="resultBox" class="muted">尚未执行实机测试。</div>
      <div class="trace-wrap" style="margin-top:10px">
        <table>
          <thead><tr><th>#</th><th>动作</th><th>原始报文</th><th>含义</th></tr></thead>
          <tbody id="traceBody"><tr><td colspan="4" class="muted">暂无记录</td></tr></tbody>
        </table>
      </div>
    </section>
  </div>
</main>

<script>
const CSRF_TOKEN = "__CSRF_TOKEN__";
let state = { mode: "offline", channel: "can0", motor_a: null, joints: [] };
let selectedJoint = 1;
let selectedOp = "d";
let previewReady = false;

async function api(path, body) {
  const opts = body === undefined
    ? { method: "GET" }
    : {
        method: "POST",
        headers: { "Content-Type": "application/json", "X-Diag-Token": CSRF_TOKEN },
        body: JSON.stringify(body),
      };
  const res = await fetch(path, opts);
  const data = await res.json();
  if (!res.ok) throw new Error(data.error || ("HTTP " + res.status));
  return data;
}

function esc(s) {
  return String(s ?? "").replace(/[&<>"']/g, c => ({ "&":"&amp;","<":"&lt;",">":"&gt;","\"":"&quot;","'":"&#39;" }[c]));
}

function renderHeader() {
  const badge = document.getElementById("modeBadge");
  const labels = { offline: "离线预览", active: "主动控制（高风险）" };
  badge.className = "badge " + state.mode;
  badge.textContent = labels[state.mode] || state.mode;
  document.getElementById("channelLabel").textContent = state.channel;
  document.getElementById("protocolSelect").value = state.motor_a || "";
  document.getElementById("activePanel").style.display = state.mode === "active" ? "block" : "none";
  document.getElementById("sharedSafetyBox").style.display = state.mode === "active" ? "block" : "none";
  document.getElementById("offlineHint").style.display = state.mode === "offline" ? "block" : "none";
  if (state.can_info) {
    document.getElementById("canInfoDetails").style.display = "block";
    document.getElementById("canInfoPre").textContent = state.can_info;
  }
}

function renderJoints() {
  const grid = document.getElementById("jointsGrid");
  const opNames = { d: "断力矩测试", "+": "正向微动", "-": "反向微动" };
  grid.innerHTML = state.joints.map(j => {
    const sel = j.joint === selectedJoint ? "selected" : "";
    const last = j.last_result
      ? `<span class="jlast" style="color:${j.last_result.ok ? 'var(--ok)' : 'var(--err)'}">${esc(opNames[j.last_result.op] || j.last_result.op)}·${j.last_result.ok ? '完成' : '中止'} (${esc(j.last_result.timestamp)})</span>`
      : `<span class="jlast muted">范围 [${j.limits[0]}, ${j.limits[1]}]</span>`;
    return `<button class="joint-btn ${sel}" onclick="selectJoint(${j.joint})">
      <span class="jid">J${j.joint}</span>
      <span class="jname">${esc(j.name)}${j.sign < 0 ? " · 反向" : ""}</span>
      ${last}
    </button>`;
  }).join("");
}

function renderProbe() {
  const results = state.probe_results || {};
  const canProbe = state.mode === "active" && document.getElementById("safetyAck").checked;
  document.getElementById("probeBody").innerHTML = state.joints.map(j => {
    const r = results[j.joint] || results[String(j.joint)];
    const btn = `<button onclick="probeOne(${j.joint})" ${canProbe ? "" : "disabled"} style="padding:4px 10px;font-size:12px">探测</button>`;
    if (!r) {
      return `<tr><td><strong>J${j.joint}</strong></td><td>${esc(j.name)}</td><td class="muted">未探测</td><td>-</td><td>-</td><td>-</td><td>-</td><td>-</td><td class="mono">-</td><td>${btn}</td></tr>`;
    }
    if (!r.online) {
      const cls = r.skipped ? "warn" : "active";
      const label = r.skipped ? "待选协议" : "无响应";
      return `<tr><td><strong>J${j.joint}</strong></td><td>${esc(j.name)}</td><td><span class="badge ${cls}">${label}</span> <span class="muted" style="font-size:11.5px">${esc(r.error || "")}</span></td><td>${r.elapsed_ms != null ? r.elapsed_ms + " ms" : "-"}</td><td>-</td><td>-</td><td>-</td><td>-</td><td class="mono">-</td><td>${btn}</td></tr>`;
    }
    const statusBadge = r.is_fault
      ? `<span class="badge active">${esc(r.state)}</span>`
      : `<span class="badge ok">${esc(r.state)}</span>`;
    const pos = r.valid_position ? `${r.position_rad >= 0 ? "+" : ""}${r.position_rad.toFixed(4)} rad<br><span class="muted">${r.position_deg >= 0 ? "+" : ""}${r.position_deg.toFixed(2)}°</span>` : "无有效位置";
    const vel = r.valid_position ? `${r.velocity >= 0 ? "+" : ""}${r.velocity.toFixed(3)} rad/s` : "-";
    const eff = r.valid_position
      ? (r.current != null ? `${r.current.toFixed(3)} A<br><span class="muted">${r.effort.toFixed(3)} Nm</span>` : `${r.effort.toFixed(3)} Nm`)
      : "-";
    const temp = r.valid_position ? `${r.temp_motor} / ${r.temp_mos} °C` : "-";
    return `<tr>
      <td><strong>J${j.joint}</strong></td>
      <td>${esc(j.name)}</td>
      <td>${statusBadge}</td>
      <td>${r.elapsed_ms} ms</td>
      <td>${pos}</td>
      <td>${vel}</td>
      <td>${eff}</td>
      <td>${temp}</td>
      <td class="mono">${esc(r.raw)}</td>
      <td>${btn}</td>
    </tr>`;
  }).join("");
}

function updateExecState() {
  const ack = document.getElementById("safetyAck").checked;
  const activeReady = state.mode === "active" && ack;
  document.getElementById("probeAllBtn").disabled = !activeReady;
  document.getElementById("execBtn").disabled = !(activeReady && previewReady);
  renderProbe();
}

async function runProbe(joints) {
  const btn = document.getElementById("probeAllBtn");
  const meta = document.getElementById("probeMeta");
  btn.disabled = true;
  meta.textContent = joints ? `正在探测 J${joints.join(", J")}…` : "正在逐个探测 J1–J7…";
  try {
    const data = await api("/api/probe", {
      joints,
      safety_ack: document.getElementById("safetyAck").checked,
    });
    state.probe_results = data.probe_results || {};
    const online = data.results.filter(r => r.online).length;
    meta.textContent = `探测完成（${data.timestamp}）：${online}/${data.results.length} 个关节有响应，已自动发送失能帧。`;
  } catch (err) {
    meta.textContent = "探测失败：" + err.message;
  } finally {
    updateExecState();
  }
}

function probeOne(j) {
  runProbe([j]);
}

async function refreshPreview() {
  document.getElementById("opTitle").textContent = `第 3 步：选择测试动作并预览报文（J${selectedJoint}）`;
  document.getElementById("opPlusBtn").textContent = selectedJoint === 7 ? "闭合方向微动" : "正向微幅点动";
  document.getElementById("opMinusBtn").textContent = selectedJoint === 7 ? "张开方向微动" : "反向微幅点动";
  document.getElementById("opSafetyTip").textContent = selectedOp === "d"
    ? "提示：断力矩（失能）本身不驱动电机，但如果臂段没有支撑，可能会因自重下垂。"
    : "提示：点动结束后会自动发送断力矩；档位越大移动越明显，请确保四周无遮挡并随时准备急停。";
  document.querySelectorAll(".op-btn").forEach(b => b.classList.toggle("selected", b.dataset.op === selectedOp));
  const alertEl = document.getElementById("opAlert");
  const frameBox = document.getElementById("frameBox");
  const jog = document.getElementById("jogSelect").value;
  previewReady = false;
  try {
    const p = await api("/api/preview", { joint: selectedJoint, op: selectedOp, jog });
    previewReady = true;
    alertEl.innerHTML = `<div class="muted" style="margin-bottom:8px">${esc(p.mode_note)}</div>`;
    let rows = `<div class="frame-row"><span>断力矩（失能）报文</span><strong>${esc(p.off_frame)}</strong></div>`;
    if (p.direction !== 0) {
      rows += `<div class="frame-row"><span>开启力矩（使能）报文</span><strong>${esc(p.on_frame)}</strong></div>`;
      rows += `<div class="frame-row"><span>点动控制报文</span><strong>${esc(p.cmd_frame)}</strong></div>`;
      rows += `<div class="frame-row"><span>执行顺序</span><span>开启力矩 → 等反馈 → ${p.duration_ms}ms 点动 → 停住 → 断力矩</span></div>`;
    }
    rows += `<div class="frame-row"><span>安全行程范围</span><span>[${p.limits[0]}, ${p.limits[1]}] rad</span></div>`;
    frameBox.innerHTML = rows;
  } catch (err) {
    alertEl.innerHTML = `<div class="alert err">${esc(err.message)}</div>`;
    frameBox.innerHTML = "";
  }
  updateExecState();
}

function selectJoint(j) {
  selectedJoint = j;
  renderJoints();
  refreshPreview();
}

document.querySelectorAll(".op-btn").forEach(btn => {
  btn.addEventListener("click", () => { selectedOp = btn.dataset.op; refreshPreview(); });
});

document.getElementById("protocolSelect").addEventListener("change", async (e) => {
  try {
    const r = await api("/api/protocol", { protocol: e.target.value });
    state.motor_a = r.motor_a;
    await refreshPreview();
  } catch (err) {
    alert(err.message);
  }
});

document.getElementById("safetyAck").addEventListener("change", updateExecState);
document.getElementById("jogSelect").addEventListener("change", refreshPreview);
document.getElementById("probeAllBtn").addEventListener("click", () => runProbe(null));

document.getElementById("execBtn").addEventListener("click", async () => {
  const btn = document.getElementById("execBtn");
  btn.disabled = true;
  btn.textContent = "执行中…";
  try {
    const r = await api("/api/execute", {
      joint: selectedJoint,
      op: selectedOp,
      jog: document.getElementById("jogSelect").value,
      safety_ack: document.getElementById("safetyAck").checked,
    });
    const resBox = document.getElementById("resultBox");
    resBox.innerHTML = `<div class="alert ${r.ok ? 'ok' : 'err'}">${esc(r.summary)}</div>`;
    document.getElementById("traceTime").textContent = r.history.timestamp;
    const rows = r.trace.map((row, idx) =>
      `<tr><td>${idx + 1}</td><td>${esc(row[0] || "")}</td><td class="mono">${esc(row[1] || "")}</td><td>${esc(row[2] || "")}</td></tr>`
    ).join("");
    document.getElementById("traceBody").innerHTML = rows || `<tr><td colspan="4" class="muted">无帧记录</td></tr>`;
    const st = await api("/api/status");
    state = st;
    renderJoints();
  } catch (err) {
    document.getElementById("resultBox").innerHTML = `<div class="alert err">${esc(err.message)}</div>`;
  } finally {
    btn.textContent = "执行单次测试";
    updateExecState();
  }
});

(async () => {
  state = await api("/api/status");
  renderHeader();
  renderJoints();
  renderProbe();
  await refreshPreview();
})();
</script>
</body>
</html>
"""


def make_handler(service: DiagService, allowed_hosts: set[str]):
    page_bytes = HTML_PAGE.replace("__CSRF_TOKEN__", html.escape(service.csrf_token, quote=True)).encode("utf-8")

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):  # noqa: A002
            return

        def _send_json(self, payload: dict, status: int = HTTPStatus.OK) -> None:
            data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _check_origin(self) -> bool:
            host = self.headers.get("Host", "")
            if host not in allowed_hosts:
                return False
            origin = self.headers.get("Origin")
            if origin:
                parsed = urlparse(origin)
                if parsed.netloc not in allowed_hosts or parsed.scheme != "http":
                    return False
            return True

        def do_GET(self):  # noqa: N802
            if not self._check_origin():
                self._send_json({"error": "仅允许本机访问"}, HTTPStatus.FORBIDDEN)
                return
            path = urlparse(self.path).path
            if path == "/":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page_bytes)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(page_bytes)
                return
            if path == "/api/status":
                self._send_json(service.status())
                return
            self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND)

        def do_POST(self):  # noqa: N802
            if not self._check_origin():
                self._send_json({"error": "仅允许本机访问"}, HTTPStatus.FORBIDDEN)
                return
            if self.headers.get("X-Diag-Token") != service.csrf_token:
                self._send_json({"error": "会话令牌无效，请刷新页面"}, HTTPStatus.FORBIDDEN)
                return
            length = int(self.headers.get("Content-Length", "0"))
            if length > 65536:
                self._send_json({"error": "请求体过大"}, HTTPStatus.REQUEST_ENTITY_TOO_LARGE)
                return
            try:
                body = json.loads(self.rfile.read(length).decode("utf-8") or "{}")
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send_json({"error": "JSON 格式错误"}, HTTPStatus.BAD_REQUEST)
                return
            path = urlparse(self.path).path
            try:
                if path == "/api/protocol":
                    self._send_json(service.set_protocol(body.get("protocol")))
                elif path == "/api/preview":
                    self._send_json(service.preview(
                        body.get("joint"),
                        body.get("op"),
                        str(body.get("jog", "small")),
                    ))
                elif path == "/api/probe":
                    self._send_json(service.probe(
                        body.get("joints"),
                        bool(body.get("safety_ack", False)),
                    ))
                elif path == "/api/execute":
                    self._send_json(service.execute(
                        body.get("joint"),
                        body.get("op"),
                        bool(body.get("safety_ack", False)),
                        str(body.get("jog", "small")),
                    ))
                else:
                    self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND)
            except ValueError as exc:
                self._send_json({"error": str(exc)}, HTTPStatus.BAD_REQUEST)
            except RuntimeError as exc:
                self._send_json({"error": str(exc)}, HTTPStatus.CONFLICT)

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--channel", default="can0", help="Linux SocketCAN 接口名")
    parser.add_argument("--motor-a", choices=["legacy", "7ff"], help="J1–3 使能协议")
    parser.add_argument("--port", type=int, default=8765, help="本机监听端口（默认 8765）")
    parser.add_argument("--no-browser", action="store_true", help="启动时不自动打开浏览器")
    parser.add_argument("--active", action="store_true", help="允许确认后单关节发帧")
    args = parser.parse_args()

    mode = "active" if args.active else "offline"
    bus = None
    can_info = ""
    try:
        if mode != "offline":
            can_info = _check_socketcan(args.channel)
            bus = can.Bus(
                interface="socketcan",
                channel=args.channel,
                ignore_config=True,
                receive_own_messages=False,
            )
        service = DiagService(mode, args.channel, args.motor_a, bus=bus, can_info=can_info)
        server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(service, set()))
        actual_port = server.server_address[1]
        allowed_hosts = {f"127.0.0.1:{actual_port}", f"localhost:{actual_port}"}
        server.RequestHandlerClass = make_handler(service, allowed_hosts)
        url = f"http://127.0.0.1:{actual_port}/"
        print(f"A1Z 单关节诊断 Web 界面已启动（{mode}）：{url}", flush=True)
        print("仅监听本机回环地址；按 Ctrl+C 退出。", flush=True)
        if not args.no_browser:
            webbrowser.open(url)
        server.serve_forever()
    except (ValueError, can.CanError, OSError, subprocess.SubprocessError, KeyboardInterrupt) as exc:
        if isinstance(exc, KeyboardInterrupt):
            print("\n已退出。")
            return
        sys.exit(f"启动中止：{exc}")
    finally:
        if bus is not None:
            bus.shutdown()


if __name__ == "__main__":
    main()
