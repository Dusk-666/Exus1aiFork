#!/usr/bin/env python3
"""Local web dashboard for the EBU6470U AMR (read-only by default).

Serves a light, card-style page on http://127.0.0.1:8471 .  The page is fed
over Server-Sent Events at 10 Hz; the browser never talks to the car directly.

Data sources
    COM10  binary telemetry over Bluetooth:
             DATA  (10 Hz) pose, IMU, 360 scan
             NAV   (10 Hz, 2026-12-06) gyro rate/clip, wheel target/feedback/PWM,
                   planner state + timing, and the firmware's event log lines
    COM8   optional USB 1 Hz text block (only when the cable is plugged in)
The map is reconstructed on the PC (same OGM parameters as the firmware); the
planned leg is the MCU's own PLAN: line, not a PC plan.

Every test session (one dashboard launch with the car) gets its own folder
test_logs/<date>_<time>_<git commit>/ in the project root (not versioned):
    info.txt      when, which commit (and whether it had local edits), ports
    bt_log.txt    the mirrored firmware log lines + every PC command, ms stamps
    bt_nav.csv    every NAV frame (10 Hz) - the post-mortem record
    usb_log.txt   the COM8 USB console, when that cable is plugged in
    runs.csv      one row per maze run: start, end, duration, goal, result

Commands (S Z M U P ?, the firmware's Bluetooth grammar) need the page's bench
switch, except STOP, which always goes out.  The scored run must not use them:
the brief keeps Sense/Think/Act on the board.

  py -3 web_dash.py --port COM10 --no-debug --http 8471
  py -3 web_dash.py --sim
"""
from __future__ import annotations

import argparse
import base64
import io
import json
import re
import subprocess
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
from PIL import Image

from dashboard import LocalOGM, SimSource, Telemetry

WEB = Path(__file__).resolve().parent / "web"
ROOT = Path(__file__).resolve().parent.parent
LOG_ROOT = ROOT / "test_logs"
NAV_CSV_KEYS = ("t_ms", "x", "y", "h", "gz", "v", "w", "tgt_l", "tgt_r", "fb_l", "fb_r",
                "pwm_l", "pwm_r", "state", "planner", "flags", "guard", "plan_us",
                "plan_us_max", "gyro_sat", "windup", "pivot_holds", "q_path",
                "goal_col", "goal_row", "scale_pct",
                # extension v1 (2026-12-08): walls, map, last no-route reason
                "wall_l", "wall_r", "wall_f", "ogm_ver", "ogm_known", "ogm_occ", "why")
BAUD = 115200
OGM_MIN = -1000
OGM_RES = 50
OGM_COLS = 100
OGM_ROWS = 100
CELL_MM = 700
ROWS = 5

# ---- Bluetooth command grammar (mirrors Core/Src/bt_protocol.c) -------------
BT_LINE_MAX = 31          # BT_LINE_MAX 32 incl. NUL; longer lines are dropped
BT_MAZE_MAX_CELL = 32
BT_SPEED_MIN = 60         # BT_SPEED_MIN/MAX_MM_S in bt_protocol.h
BT_SPEED_MAX = 360
SPEED_BOOT = 288          # PATH_V_MAX_MM_S: what the car uses after a reset
ACK_WAIT_S = 3.0
RE_CRUISE = re.compile(r"^\[speed\] cruise (?:\d+ -> )?(\d+) mm/s|^\[cont\] continuous: .*cruise (\d+) mm/s")


def parse_cmd(text: str) -> tuple[str | None, str | None]:
    """Normalise one command line the way the car parses it.
    Returns (line, None) or (None, reason in Chinese)."""
    t = " ".join(str(text).strip().split())
    if not t:
        return None, "空命令"
    if len(t) > BT_LINE_MAX:
        return None, f"超过 {BT_LINE_MAX} 个字符，小车会整行丢掉"
    u = t.upper()
    parts = u.split(" ")
    k = parts[0]
    if k in ("S", "Z", "P", "?"):
        return (k, None) if len(parts) == 1 else (None, f"{k} 后面不能带参数")
    if k == "M":
        if len(parts) == 1:
            return "M", None
        if len(parts) == 3 and parts[1].isdigit() and parts[2].isdigit():
            c, r = int(parts[1]), int(parts[2])
            if 1 <= c <= BT_MAZE_MAX_CELL and 1 <= r <= BT_MAZE_MAX_CELL:
                return f"M {c} {r}", None
            return None, "M 的格号从 1 开始（5×5 场地是 1..5）"
        return None, "M 的写法：M（去出口）或 M 列 行，例如 M 5 1"
    if k == "O":
        if len(parts) in (3, 4) and parts[1].isdigit() and parts[2].isdigit():
            c, r = int(parts[1]), int(parts[2])
            if not (1 <= c <= BT_MAZE_MAX_CELL and 1 <= r <= BT_MAZE_MAX_CELL):
                return None, "O 的格号从 1 开始（5×5 场地是 1..5）"
            if len(parts) == 4:
                if not parts[3].isdigit():
                    return None, "O 的航向必须是 0–3 的整数"
                h = int(parts[3])
                if not (0 <= h <= 3):
                    return None, "O 的航向范围 0–3（北、东、南、西）"
                return f"O {c} {r} {h}", None
            return f"O {c} {r}", None
        return None, "O 的写法：O 列 行 [航向]，例如 O 4 5 0"
    if k == "X":
        if len(parts) == 3 and parts[1] in ("E", "I") and parts[2] in ("0", "1"):
            return " ".join(parts), None
        return None, "X E 0/1 设置脱困，X I 0/1 设置 IMU 补帧"
    if k == "V":
        if len(parts) == 1:
            return "V", None
        if len(parts) == 2 and parts[1].isdigit():
            v = int(parts[1])
            if BT_SPEED_MIN <= v <= BT_SPEED_MAX:
                return f"V {v}", None
            return None, f"速度范围 {BT_SPEED_MIN}..{BT_SPEED_MAX} mm/s"
        return None, "V 的写法：V（查询）或 V 速度，例如 V 180"
    if k == "G":
        return None, "G 已随逐段导航删除，请用 M 列 行"
    return None, f"小车不认识 {k}，可用：S Z M O X V P ?"


def ack_prefix(line: str) -> str | None:
    """The firmware log line that proves the car acted on a command."""
    k = line.split(" ")[0]
    return {"S": "[nav] STOP", "Z": "[nav] ZERO", "M": "[maze] run",
            "O": "[ui] start saved", "V": "[speed]", "X": "[feature]"}.get(k)


def git_desc() -> tuple[str, str]:
    """(short commit, 'clean'/'dirty') of the project, or ('nogit', '')."""
    try:
        sha = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT,
                             capture_output=True, text=True, timeout=5).stdout.strip()
        dirty = subprocess.run(["git", "status", "--porcelain", "--untracked-files=no"],
                               cwd=ROOT, capture_output=True, text=True,
                               timeout=5).stdout.strip()
        return (sha or "nogit"), ("dirty" if dirty else "clean")
    except (OSError, subprocess.SubprocessError):
        return "nogit", ""


def ogm_data_uri(ogm: LocalOGM) -> str:
    p = 1.0 / (1.0 + np.exp(-ogm.logodds))
    img = np.empty((OGM_ROWS, OGM_COLS, 3), dtype=np.uint8)
    img[:, :] = (248, 250, 252)
    img[p <= 0.35] = (219, 234, 254)
    img[p >= 0.65] = (30, 41, 59)
    img = np.flipud(img)                 # canvas y grows down; north on top
    im = Image.fromarray(img, "RGB").resize((400, 400), Image.NEAREST)
    buf = io.BytesIO()
    im.save(buf, "PNG")
    return "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode("ascii")


class State:
    def __init__(self, sim: bool, ports: str = "") -> None:
        self.sim = sim
        self.sim_features = {"E": False, "I": False}
        self.mode_ready = False
        self.nav_revision = 0
        self.lock = threading.Lock()
        self.tel = Telemetry()
        self.ogm = LocalOGM()
        self.trail: list[list[float]] = []
        self.plan: list[list[float]] = []
        self.ogm_origin_cell: tuple[int, int] | None = None
        self.speed_hist: deque[float] = deque(maxlen=300)
        self.speed = 0.0
        self.prev: tuple[float, float, float] | None = None
        self.last_trail = 0.0
        self.mcu: dict[str, str] = {}
        self.events: deque[str] = deque(maxlen=8)
        self.maze = {"state": "-", "goal": "5,1"}
        self.goal_cell = (5, 1)
        self.start_cell = (4, 5)
        self.start_heading = 0
        self.start_ack = None
        self.bench = False
        self.run_start: float | None = None
        self.run_done: float | None = None
        self.ser = None
        self.debug_ser = None
        self.link_status = "connecting"
        self.write_lock = threading.Lock()
        self.debug_write_lock = threading.Lock()
        self.icp_mode: str | None = None
        self.icp_pending: str | None = None
        self.icp_pending_since = 0.0
        self.ogm_uri = ""
        self.ogm_tick = 0
        self.frames = 0
        # NAV frames + mirrored firmware log (Bluetooth), recorded to disk.
        self.nav: dict = {}
        self.btlog: deque[str] = deque(maxlen=400)
        self.log_seen = 0
        # Commands: dict entries {id, ts, t, text, st, note, ack}.  st is one of
        # sent (waiting for the car's log line), ok, noack, fail, abort, info.
        self.cmd_log: deque[dict] = deque(maxlen=30)
        self.cmd_seq = 0
        # STOP generation: bumped by every STOP; a command sequence (Z,Z,M)
        # checks it under write_lock right before each write, so nothing it
        # still had queued goes out after a STOP.
        self.stop_gen = 0
        self.seq_lock = threading.Lock()
        # Per-session log folder (see the module docstring).
        self.rec_lock = threading.Lock()
        self.rec_txt = None
        self.rec_csv = None
        self.rec_usb = None
        self.rec_runs = None
        self.rec_dir: Path | None = None
        self.rec_name = ""
        self.cur_run: dict | None = None
        # Cruise speed as last reported by the car ([speed] / [cont] lines);
        # None = not seen since this page (or the car) started.
        self.cruise: int | None = None
        self.cruise_t = 0.0
        if not sim:
            try:
                sha, dirty = git_desc()
                stamp = time.strftime("%Y-%m-%d_%H%M%S")
                d = LOG_ROOT / f"{stamp}_{sha}"
                d.mkdir(parents=True, exist_ok=True)
                with open(d / "info.txt", "w", encoding="utf-8") as f:
                    f.write(f"开始时间  {time.strftime('%Y-%m-%d %H:%M:%S')}\n"
                            f"代码提交  {sha} ({dirty})\n"
                            f"端口      {ports}\n"
                            f"备注      （测试目的 / 场地 / 现象，可手动补写）\n")
                self.rec_txt = open(d / "bt_log.txt", "a", encoding="utf-8")
                self.rec_csv = open(d / "bt_nav.csv", "a", encoding="utf-8")
                self.rec_csv.write("pc_time," + ",".join(NAV_CSV_KEYS) + "\n")
                self.rec_csv.flush()
                self.rec_runs = open(d / "runs.csv", "a", encoding="utf-8")
                self.rec_runs.write("start,end,duration_s,goal,result\n")
                self.rec_runs.flush()
                self.rec_dir = d
                self.rec_name = f"test_logs/{d.name}/"
                print(f"[log] recording to {d}")
            except OSError as exc:
                print(f"[warn] cannot record logs: {exc}")

    # ------------------------------------------------------------- recording
    @staticmethod
    def _stamp(now: float) -> str:
        return time.strftime("%H:%M:%S", time.localtime(now)) + f".{int(now * 1000) % 1000:03d}"

    def rec_bt(self, text: str) -> None:
        if self.rec_txt is None:
            return
        with self.rec_lock:
            try:
                self.rec_txt.write(f"{self._stamp(time.time())} {text}\n")
                self.rec_txt.flush()
            except OSError:
                pass

    def rec_usb_line(self, line: str) -> None:
        if self.rec_dir is None:
            return
        with self.rec_lock:
            try:
                if self.rec_usb is None:
                    self.rec_usb = open(self.rec_dir / "usb_log.txt", "a", encoding="utf-8")
                self.rec_usb.write(f"{self._stamp(time.time())} {line}\n")
                self.rec_usb.flush()
            except OSError:
                pass

    def _run_row(self, end: float, result: str) -> None:
        """Caller holds self.lock."""
        run = self.cur_run
        self.cur_run = None
        if run is None or self.rec_runs is None:
            return
        res = result.replace('"', "'")
        with self.rec_lock:
            try:
                self.rec_runs.write(
                    f"{time.strftime('%H:%M:%S', time.localtime(run['start']))},"
                    f"{time.strftime('%H:%M:%S', time.localtime(end))},"
                    f"{end - run['start']:.1f},\"{run['goal']}\",\"{res}\"\n")
                self.rec_runs.flush()
            except OSError:
                pass

    # -------------------------------------------------------------- commands
    def link_up(self) -> bool:
        return self.sim or self.ser is not None

    def _log_cmd(self, text: str, st: str, note: str = "") -> None:
        now = time.time()
        with self.lock:
            self.cmd_seq += 1
            self.cmd_log.append({"id": self.cmd_seq, "ts": now,
                                 "t": time.strftime("%H:%M:%S", time.localtime(now)),
                                 "text": text, "st": st, "note": note,
                                 "ack": ack_prefix(text) if st == "sent" else None})
        tag = {"sent": "PC>", "fail": "PC! (写串口失败)", "abort": "PC- (被 STOP 取消)",
               "info": "PC#"}.get(st, "PC>")
        self.rec_bt(f"{tag} {text}")

    def write_cmd(self, text: str, gen: int | None = None) -> str:
        """Write one line.  Returns 'ok', 'fail', or 'abort' (a STOP arrived
        after the sequence started; checked under the same lock as the write,
        so a STOP is never overtaken by an older command)."""
        with self.write_lock:
            if gen is not None and gen != self.stop_gen:
                return "abort"
            if self.sim:
                threading.Timer(0.15, self._sim_echo, args=(text,)).start()
                return "ok"
            if self.ser is None:
                return "fail"
            try:
                self.ser.write((text + "\r\n").encode("ascii"))
                return "ok"
            except Exception:  # noqa: BLE001
                return "fail"

    def send_stop(self) -> bool:
        """STOP: never waits for a running sequence, cancels what it had left."""
        with self.write_lock:
            self.stop_gen += 1
        r = self.write_cmd("S")
        self._log_cmd("S", "sent" if r == "ok" else "fail")
        return r == "ok"

    def run_seq(self, seq: list[tuple[str, float]], origin: tuple[int, int, int] | None = None) -> dict:
        """Send (line, pause-after) pairs.  One sequence at a time."""
        if not self.seq_lock.acquire(blocking=False):
            return {"busy": True}
        try:
            gen = self.stop_gen
            sent: list[str] = []
            for i, (text, pause) in enumerate(seq):
                if text.split()[0] == "M":
                    error = self._prepare_navigation(gen)
                    if error is not None:
                        return {"ok": False, "sent": sent, **error}
                if origin is not None and i == 0:
                    with self.lock:
                        self.start_ack = None
                r = self.write_cmd(text, gen)
                if r == "abort":
                    rest = " ".join(t for t, _ in seq[i:])
                    self._log_cmd(rest, "abort", "STOP 打断了这组命令，剩下的没发")
                    return {"ok": False, "sent": sent, "aborted": True}
                self._log_cmd(text, "sent" if r == "ok" else "fail")
                if r != "ok":
                    return {"ok": False, "sent": sent, "error": "写串口失败（蓝牙断了？）"}
                sent.append(text)
                if origin is not None and i == 0:
                    deadline = time.monotonic() + ACK_WAIT_S
                    expected = f"[ui] start saved {origin[0]},{origin[1]} heading {origin[2]}"
                    while gen == self.stop_gen:
                        with self.lock:
                            ack = self.start_ack
                        if ack == expected:
                            break
                        if ack and ack.startswith("[ui] start rejected:"):
                            return {"ok": False, "sent": sent, "error": ack}
                        if time.monotonic() >= deadline:
                            return {"ok": False, "sent": sent, "error": "未收到匹配的车端起点确认，发车已取消"}
                        time.sleep(0.02)
                if origin is not None and text.startswith("M "):
                    with self.lock:
                        self.start_cell = origin[:2]
                        self.start_heading = origin[2]
                        self.ogm.clear()
                        self.trail.clear()
                        self.plan = []
                        self.prev = None
                        self.ogm_uri = ""
                        self.ogm_origin_cell = self.start_cell
                end = time.time() + pause
                while time.time() < end:
                    if gen != self.stop_gen:
                        break
                    time.sleep(0.02)
            return {"ok": True, "sent": sent}
        finally:
            self.seq_lock.release()

    def _prepare_navigation(self, gen: int) -> dict | None:
        # Use a fresh NAV frame after sending the idempotent setup command.
        # Firmware does not print a reply if the mode was already selected.
        deadline = time.monotonic() + ACK_WAIT_S
        with self.lock:
            was_running = self.nav.get("run", False) or (
                self.sim and self.run_start is not None and self.run_done is None)
        if was_running:
            return {"error": "请先停车，再发起新任务"}
        result = self.write_cmd("U 1", gen)
        if result == "abort":
            return {"aborted": True}
        if result != "ok":
            return {"error": "写串口失败（蓝牙断了？）"}
        self.rec_bt("PC> U 1")
        with self.lock:
            revision = self.nav_revision
        while gen == self.stop_gen:
            with self.lock:
                fresh = self.nav_revision != revision
                if self.sim and self.mode_ready:
                    return None
                if fresh and not self.nav.get("run") and self.nav.get("bypass") and not self.nav.get("guard_armed"):
                    return None
            if not self.link_up():
                return {"error": "蓝牙已断开，任务未发送"}
            if time.monotonic() >= deadline:
                return {"error": "未收到车端运行设置确认，任务未发送"}
            time.sleep(0.02)
        return {"aborted": True}

    def _sim_echo(self, text: str) -> None:
        """--sim: answer like the firmware so the page can be tried without a car."""
        k = text.split(" ")[0]
        now = time.time()
        if text == "U 1":
            with self.lock:
                self.mode_ready = True
            return
        if k == "O":
            _, col, row, *heading = text.split()
            lines = [f"[ui] start saved {col},{row} heading {heading[0] if heading else '0'}"]
        elif k == "X":
            _, feature, on = text.split()
            with self.lock:
                accepted = self.run_start is None or self.run_done is not None
                if accepted:
                    self.sim_features[feature] = on == "1"
                value = int(self.sim_features[feature])
            lines = [f"[feature] {feature} {value} {'ok' if accepted else 'rejected'}"]
        elif k == "V":
            with self.lock:
                old = self.cruise if self.cruise is not None else SPEED_BOOT
                self._sim_cruise = int(text[2:]) if len(text) > 1 else getattr(self, "_sim_cruise", old)
            v = self._sim_cruise
            lines = [f"[speed] cruise {old} -> {v} mm/s (sim)" if len(text) > 1
                     else f"[speed] cruise {v} mm/s (boot {SPEED_BOOT}, range {BT_SPEED_MIN}..{BT_SPEED_MAX}) (sim)"]
        else:
            lines = {"S": ["[nav] STOP: Q_Path cleared, PWM to 0 (sim)", "[maze] run stopped (sim)"],
                     "Z": ["[nav] ZERO: Q_Path cleared, pose + encoders will zero (sim)"],
                     "M": [f"[maze] run 5x5 cell 700 mm (sim) -> goal {text[2:] or 'exit'}"]}.get(k, [])
        with self.lock:
            for ln in lines:
                self.btlog.append(time.strftime("%H:%M:%S ", time.localtime(now)) + ln)
                self.on_event_line(ln)

    # ------------------------------------------------------------ BT NAV/log
    def on_nav(self, tel: Telemetry) -> None:
        tel.new_nav = False
        nav = dict(tel.nav)
        # log_lines is a bounded deque; log_total counts every line ever added,
        # so the difference is exactly what arrived since the last call.
        fresh = min(len(tel.log_lines), tel.log_total - self.log_seen)
        self.log_seen = tel.log_total
        new_lines = list(tel.log_lines)[-fresh:] if fresh > 0 else []
        now = time.time()
        with self.lock:
            self.nav = nav
            self.nav_revision += 1
            for ln in new_lines:
                if not ln.startswith("[guard]"):
                    self.btlog.append(time.strftime("%H:%M:%S ", time.localtime(now)) + ln)
                self.on_event_line(ln)
        if self.rec_csv is not None:
            try:
                with self.rec_lock:
                    self.rec_csv.write(f"{now:.3f}," + ",".join(str(nav.get(k, "")) for k in NAV_CSV_KEYS) + "\n")
                    for ln in new_lines:
                        self.rec_txt.write(f"{self._stamp(now)} {ln}\n")
                    # Flush every frame: a crash or a closed window must not
                    # lose the last seconds before an incident.
                    self.rec_csv.flush()
                    self.rec_txt.flush()
            except OSError:
                pass

    def on_event_line(self, line: str) -> None:
        """Run timing + event list + command replies, from either the USB or
        the Bluetooth log.  Caller holds self.lock."""
        now = time.time()
        if line.startswith("[icp] APPLY") or line.startswith("[1s] ICP APPLY:"):
            self.icp_mode = "apply"
            self.icp_pending = None
        elif line.startswith("[icp] SHADOW") or line.startswith("[1s] ICP SHADOW:"):
            self.icp_mode = "shadow"
            self.icp_pending = None
        elif line.startswith("[reset]"):
            self.icp_mode = None
            self.icp_pending = None
        if line.startswith(("[ui] start saved ", "[ui] start rejected:")):
            self.start_ack = line
        feature_ack = line.split() if line.startswith("[feature] ") else None
        for e in self.cmd_log:          # oldest first: the first waiting match
            if feature_ack and (len(feature_ack) != 4 or
                                not e["text"].startswith(f"X {feature_ack[1]} ")):
                continue
            origin_rejected = e["text"].startswith("O ") and line.startswith("[ui] start rejected:")
            if (e["st"] == "sent" and e["ack"] and (line.startswith(e["ack"]) or origin_rejected)
                    and now - e["ts"] < ACK_WAIT_S + 2.0):
                rejected = origin_rejected or (feature_ack and feature_ack[3] == "rejected")
                e["st"] = "fail" if rejected else "ok"
                e["note"] = line[:90]
                break
        m = RE_CRUISE.match(line)
        if m:
            self.cruise = int(m.group(1) or m.group(2))
            self.cruise_t = now
        elif line.startswith("[reset]"):
            self.cruise = None    # the car rebooted: back to its boot value
        if line.startswith("[maze] run ") and not line.startswith(("[maze] run stopped", "[maze] run failed")):
            if self.cur_run is not None:
                self._run_row(now, "被新的运行取代")
            self.run_start = now
            self.run_done = None
            self.cur_run = {"start": now, "goal": line[len("[maze] run "):][:60]}
        elif (line.startswith("[maze] goal") or line.startswith("[maze] summary") or
              line.startswith("[maze] run stopped") or line.startswith("[maze] run failed") or
              line.startswith("[maze] interrupted") or line.startswith("[maze] giving up") or
              line.startswith("[maze] no route")):
            if self.run_start is not None and self.run_done is None:
                self.run_done = now
            if self.cur_run is not None:
                self._run_row(now, line[:120])
        if line.startswith(("[maze]", "[cont]", "[plan]")):
            self.events.append(line)

    # ---------------------------------------------------------------- data
    def on_data(self, tel: Telemetry) -> None:
        with self.lock:
            tel.new_data = False
            start_col, start_row = self.start_cell
            origin_x = (start_col - 1) * 700
            origin_y = (5 - start_row) * 700
            if self.ogm_origin_cell != self.start_cell:
                self.ogm.clear()
                self.trail.clear()
                self.ogm_origin_cell = self.start_cell
            east, north = ((tel.x, tel.y), (tel.y, -tel.x),
                           (-tel.x, -tel.y), (-tel.y, tel.x))[self.start_heading]
            self.ogm.integrate(east + origin_x, north + origin_y,
                               tel.heading - self.start_heading * 90, tel.scan)
            now = time.time()
            if now - self.last_trail > 0.2:
                self.last_trail = now
                self.trail.append([round(tel.x, 1), round(tel.y, 1)])
                self.trail = self.trail[-600:]
            if self.prev is not None:
                dt = now - self.prev[2]
                if dt > 0.01:
                    self.speed = ((tel.x - self.prev[0]) ** 2 + (tel.y - self.prev[1]) ** 2) ** 0.5 / dt
            self.prev = (tel.x, tel.y, now)
            self.speed_hist.append(self.speed)
            self.frames += 1

    # ------------------------------------------------------------ snapshot
    def _cmd_view(self, now: float) -> list[dict]:
        """Caller holds self.lock.  Ages out replies that never came."""
        out = []
        for e in self.cmd_log:
            if e["st"] == "sent":
                if e["ack"] is None:
                    e["st"], e["note"] = "info", "这条命令小车不回执"
                elif now - e["ts"] > ACK_WAIT_S:
                    e["st"] = "noack"
                    e["note"] = f"{ACK_WAIT_S:.0f} 秒内没看到小车回执"
            out.append({k: e[k] for k in ("id", "t", "text", "st", "note")})
        return out

    def snapshot(self) -> dict:
        with self.lock:
            now = time.time()
            if self.icp_pending and now - self.icp_pending_since > 3.0:
                self.icp_pending = None
            self.ogm_tick += 1
            if self.ogm_tick % 2 == 1 or not self.ogm_uri:
                self.ogm_uri = ogm_data_uri(self.ogm)
            occ, free = self.ogm.counts()
            run_ms = 0.0
            if self.run_start is not None:
                end = self.run_done if self.run_done is not None else time.time()
                run_ms = max(0.0, (end - self.run_start) * 1000.0)
            run_state = "idle"
            if self.run_start is not None:
                run_state = "done" if self.run_done is not None else "running"
            return {
                "sim": self.sim,
                "t": time.time(),
                "pose": {"x": round(self.tel.x, 1), "y": round(self.tel.y, 1),
                         "h": round(self.tel.heading, 1), "imu": round(self.tel.imu_heading, 1),
                         "speed": round(self.speed, 1)},
                "scan": [int(v) for v in self.tel.scan],
                "trail": self.trail[-600:],
                "plan": self.plan,
                "ogm": {"png": self.ogm_uri, "known": occ + free, "occ": occ, "free": free},
                "goal": {"col": self.goal_cell[0], "row": self.goal_cell[1]},
                "start": {"col": self.start_cell[0], "row": self.start_cell[1],
                          "heading": self.start_heading},
                "link": {"frames": self.tel.frames, "data": self.tel.data_frames,
                         "crc": self.tel.crc_errors,
                         "bps": self.tel.stats.get("bytes_per_s", 0),
                         "drops": self.tel.stats.get("drops", 0)},
                "mcu": self.mcu,
                "maze": self.maze,
                "run_ms": round(run_ms, 1),
                "run_state": run_state,
                "events": list(self.events),
                "bench": self.bench,
                "nav": {key: value for key, value in self.nav.items()
                        if key not in ("guard", "guard_armed", "bypass")},
                "features": {"available": self.sim or bool(self.nav.get("flags", 0) & 0x80),
                             "escape": self.sim_features["E"] if self.sim else bool(self.nav.get("flags", 0) & 0x20),
                             "imu": self.sim_features["I"] if self.sim else bool(self.nav.get("flags", 0) & 0x40)},
                "nav_frames": self.tel.nav_frames,
                "icp": {"mode": self.icp_mode, "pending": self.icp_pending,
                        "available": self.debug_ser is not None and self.debug_ser.is_open},
                "btlog": list(self.btlog)[-80:],
                "cmdlog": self._cmd_view(time.time()),
                "seq_busy": self.seq_lock.locked(),
                "link_up": self.link_up(),
                "speed": {"cruise": self.cruise, "boot": SPEED_BOOT,
                          "min": BT_SPEED_MIN, "max": BT_SPEED_MAX},
                "rec": self.rec_name,
                "link_status": self.link_status,
            }


class TelemetryReader(threading.Thread):
    """Reads COM10.  The Bluetooth SPP port often refuses to open for a few
    seconds (Windows error 121, "semaphore timeout") when the radio link is not
    up yet, and drops when the car is power-cycled.  Instead of crashing, keep
    retrying every 3 s and reconnect after a drop; the page shows the state."""

    def __init__(self, state: State, port: str) -> None:
        super().__init__(daemon=True)
        self.state = state
        self.port = port
        self.sim = SimSource() if state.sim else None
        self.running = True
        state.link_status = "sim" if state.sim else "connecting"

    def _open(self) -> bool:
        import serial
        try:
            ser = serial.Serial(self.port, BAUD, timeout=0)
        except Exception as exc:  # noqa: BLE001
            msg = str(exc)
            if self.state.link_status != "retrying":
                print(f"[link] {self.port} not available yet ({msg[:80]}) - retrying every 3 s")
            self.state.link_status = "retrying"
            return False
        with self.state.write_lock:
            self.state.ser = ser
        self.state.link_status = "connected"
        print(f"[link] {self.port} connected")
        return True

    def _drop(self) -> None:
        with self.state.write_lock:
            try:
                if self.state.ser is not None:
                    self.state.ser.close()
            except Exception:  # noqa: BLE001
                pass
            self.state.ser = None
        self.state.link_status = "retrying"
        print(f"[link] {self.port} lost - reconnecting")

    def run(self) -> None:
        while self.running:
            if self.sim is not None:
                data = self.sim.read()
                if data:
                    self.state.tel.feed(data)
            else:
                if self.state.ser is None:
                    if not self._open():
                        time.sleep(3.0)
                        continue
                try:
                    data = self.state.ser.read(8192)
                except Exception:  # noqa: BLE001
                    self._drop()
                    time.sleep(1.0)
                    continue
                if data:
                    self.state.tel.feed(data)
            if self.state.tel.new_data:
                self.state.on_data(self.state.tel)
            if self.state.tel.new_nav:
                self.state.on_nav(self.state.tel)
            time.sleep(0.01)


class McuReader(threading.Thread):
    def __init__(self, state: State, port: str) -> None:
        super().__init__(daemon=True)
        import serial
        self.state = state
        self.ser = serial.Serial(port, BAUD, timeout=0.2)
        with state.debug_write_lock:
            state.debug_ser = self.ser
        self.running = True

    def run(self) -> None:
        buf = bytearray()
        while self.running:
            try:
                data = self.ser.read(4096)
            except Exception:  # noqa: BLE001
                with self.state.debug_write_lock:
                    if self.state.debug_ser is self.ser:
                        self.state.debug_ser = None
                break
            if not data:
                continue
            buf.extend(data)
            while b"\n" in buf:
                line, _, rest = buf.partition(b"\n")
                buf = bytearray(rest)
                self.handle(line.decode("utf-8", "replace").strip())

    def handle(self, line: str) -> None:
        if not line:
            return
        s = self.state
        s.rec_usb_line(line)
        if line.startswith("[icp] APPLY") or line.startswith("[1s] ICP APPLY:"):
            with s.lock:
                s.icp_mode = "apply"
                s.icp_pending = None
        elif line.startswith("[icp] SHADOW") or line.startswith("[1s] ICP SHADOW:"):
            with s.lock:
                s.icp_mode = "shadow"
                s.icp_pending = None
        elif line.startswith("[reset]"):
            with s.lock:
                s.icp_mode = None
                s.icp_pending = None
        if line.startswith("[1s] PLAN:"):
            rest = line[len("[1s] PLAN:"):].strip()
            if rest == "--":
                pts = []
            else:
                parts = rest.split()
                pts = []
                if parts and parts[0].startswith("n"):
                    n = int(parts[0][1:])
                    for p in parts[1:n + 1]:
                        try:
                            x, y = p.split(",")
                            pts.append([float(x), float(y)])
                        except ValueError:
                            break
            with s.lock:
                s.plan = pts
        elif line.startswith("[1s] T10:"):
            s.mcu["T10"] = line[5:]
        elif line.startswith("[1s] T50:"):
            s.mcu["T50"] = line[5:]
        elif line.startswith("[1s] STK:"):
            s.mcu["STK"] = line[5:]
        elif line.startswith("[1s] SAFE:"):
            s.mcu["SAFE"] = line[10:]
        elif line.startswith("[1s] P:"):
            m = re.search(r"MZ: (\S+) (\d+),(\d+)", line)
            if m:
                with s.lock:
                    s.maze = {"state": m.group(1), "goal": f"{m.group(2)},{m.group(3)}"}
        elif line.startswith("["):
            # Event lines: when the Bluetooth NAV log is live it already carries
            # these, so only use the USB copy when no NAV frames arrive.
            if s.tel.nav_frames == 0:
                with s.lock:
                    s.on_event_line(line)


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.0"
    state: State

    def log_message(self, fmt, *args):  # silence the per-request log
        pass

    def _send(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802
        path = self.path.split("?")[0]
        if path == "/api/state":
            body = json.dumps(self.state.snapshot(), separators=(",", ":")).encode()
            self._send(200, body, "application/json")
            return
        if path == "/events":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "close")
            self.end_headers()
            try:
                while True:
                    snap = self.state.snapshot()
                    self.wfile.write(b"data: " + json.dumps(snap, separators=(",", ":")).encode() + b"\n\n")
                    self.wfile.flush()
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError):
                return
        files = {"/": "index.html", "/index.html": "index.html",
                 "/style.css": "style.css", "/app.js": "app.js"}
        name = files.get(path)
        if name is None:
            self._send(404, b"not found", "text/plain")
            return
        p = WEB / name
        if not p.exists():
            self._send(404, b"missing file", "text/plain")
            return
        ctype = {"html": "text/html; charset=utf-8",
                 "css": "text/css; charset=utf-8",
                 "js": "application/javascript; charset=utf-8"}[name.split(".")[-1]]
        self._send(200, p.read_bytes(), ctype)

    def _json(self, code: int, obj: dict) -> None:
        self._send(code, json.dumps(obj, ensure_ascii=False).encode("utf-8"),
                   "application/json; charset=utf-8")

    def do_POST(self) -> None:  # noqa: N802
        length = int(self.headers.get("Content-Length", "0"))
        try:
            body = json.loads(self.rfile.read(length) or b"{}")
        except json.JSONDecodeError:
            self._json(400, {"error": "请求格式错误"})
            return
        s = self.state
        path = self.path.split("?")[0]
        if path == "/api/icp":
            mode = str(body.get("mode", ""))
            if mode not in ("shadow", "apply"):
                self._json(400, {"error": "ICP 模式只能是 shadow 或 apply"})
                return

            with s.debug_write_lock:
                debug_ser = s.debug_ser
                with s.lock:
                    if not s.bench:
                        self._json(403, {"error": "先打开台架控制开关"})
                        return
                    if not s.tel.nav_frames:
                        self._json(409, {"error": "等待蓝牙 NAV 状态后再切换 ICP"})
                        return
                    if s.nav.get("run"):
                        self._json(409, {"error": "迷宫运行中不能切换 ICP 模式"})
                        return
                    if s.icp_pending:
                        self._json(409, {"error": "正在等待上一次 ICP 模式切换回执"})
                        return
                    if s.icp_mode is None:
                        self._json(409, {"error": "尚未从 COM8 读取到 ICP 当前模式"})
                        return
                    if s.icp_mode == mode:
                        self._json(200, {"mode": mode, "changed": False})
                        return
                    if debug_ser is None or not debug_ser.is_open:
                        self._json(503, {"error": "COM8 调试串口不可用，无法切换 ICP"})
                        return
                    s.icp_pending = mode
                    s.icp_pending_since = time.time()
                try:
                    debug_ser.write(b"j")
                    debug_ser.flush()
                except Exception as exc:  # noqa: BLE001
                    with s.lock:
                        s.icp_pending = None
                    self._json(503, {"error": f"COM8 写入失败：{exc}"})
                    return

            s.rec_bt(f"PC> ICP {mode.upper()} requested via COM8 j")
            self._json(202, {"mode": mode, "changed": True})
            return
        if path == "/api/bench":
            with s.lock:
                s.bench = bool(body.get("on"))
            s._log_cmd("台架控制 " + ("开" if s.bench else "关"), "info")
            self._json(200, {"bench": s.bench})
            return
        if path != "/api/cmd":
            self._send(404, b"not found", "text/plain")
            return
        action = str(body.get("action", ""))
        raw_line = None
        if action == "raw":
            raw_line, err = parse_cmd(body.get("text", ""))
            if err:
                self._json(400, {"error": err})
                return
        # STOP first: no bench switch, no waiting for a sequence in progress.
        if action == "stop" or raw_line == "S":
            if not s.link_up():
                self._json(503, {"error": "蓝牙未连接，STOP 发不出去——请直接按车上的键或断电"})
                return
            ok = s.send_stop()
            self._json(200 if ok else 503, {"ok": ok, "sent": ["S"],
                                            **({} if ok else {"error": "写串口失败"})})
            return
        if not s.link_up():
            self._json(503, {"error": "蓝牙未连接（COM10 重连中）"})
            return
        if not s.bench:
            self._json(403, {"error": "先打开右上角的台架控制开关"})
            return

        def cell(v):
            if isinstance(v, list) and len(v) == 2 and all(type(n) is int and 1 <= n <= 5 for n in v):
                return tuple(v)
            return None

        origin = None
        if action == "raw":
            seq = [(raw_line, 0.0)]
        elif action == "start":
            mode = str(body.get("mode", "maze"))
            if mode == "maze":
                # Z twice with a gap (the first write after the SPP port opens
                # is sometimes swallowed, see tools/bt_run.ps1), then a settle
                # before M so the pose reset has run.
                goal, start = cell(body.get("goal")), cell(body.get("start"))
                heading = body.get("heading", 0)
                if start is None or goal is None or type(heading) is not int or not 0 <= heading <= 3:
                    self._json(400, {"error": "起点、终点或朝向无效"})
                    return
                if start == goal:
                    self._json(400, {"error": "起点和终点必须不同"})
                    return
                with s.lock:
                    running = s.nav.get("run", False) or (s.run_start is not None and s.run_done is None)
                if running:
                    self._json(409, {"error": "请先停车，再设置新起点"})
                    return
                origin = (*start, heading)
                seq = [(f"O {start[0]} {start[1]} {heading}", 0.0),
                       ("Z", 0.25), ("Z", 0.7), (f"M {goal[0]} {goal[1]}", 0.0)]
            elif mode == "return":
                with s.lock:
                    start = s.start_cell
                seq = [(f"M {start[0]} {start[1]}", 0.0)]
            else:
                self._json(400, {"error": "mode 只能是 maze / return"})
                return
        else:
            seq = {
                "zero": [("Z", 0.25), ("Z", 0.0)],
                "speed_query": [("V", 0.0)],
            }.get(action)
            if action == "speed":
                try:
                    seq = [(f"V {int(body.get('value'))}", 0.0)]
                except (TypeError, ValueError):
                    self._json(400, {"error": "速度要填整数 mm/s"})
                    return
            if seq is None:
                self._json(400, {"error": f"未知操作 {action}"})
                return
        for text, _ in seq:
            line, err = parse_cmd(text)
            if err:
                self._json(400, {"error": f"{text}: {err}"})
                return
        res = s.run_seq(seq, origin)
        if res.get("busy"):
            self._json(409, {"error": "上一组命令还在发送（开始序列约 1 秒），STOP 不受影响"})
            return
        # Only an M that actually went out changes what the map shows.
        sent_m = [t for t in res.get("sent", []) if t.startswith("M ")]
        if sent_m:
            p = sent_m[-1].split(" ")
            with s.lock:
                s.goal_cell = (int(p[1]), int(p[2]))
        self._json(200 if res.get("ok") or res.get("aborted") else 503, res)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM10")
    ap.add_argument("--debug-port", default="COM8")
    ap.add_argument("--no-debug", action="store_true",
                    help="do not open the COM8 console (Bluetooth-only run)")
    ap.add_argument("--http", type=int, default=8471)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()

    usb = "关" if (args.sim or args.no_debug) else args.debug_port
    state = State(sim=args.sim, ports=f"蓝牙 {args.port} · USB {usb}")
    Handler.state = state
    TelemetryReader(state, args.port).start()
    if args.debug_port and not args.sim and not args.no_debug:
        try:
            McuReader(state, args.debug_port).start()
        except Exception as exc:  # noqa: BLE001
            print(f"[warn] debug port {args.debug_port}: {exc}")

    url = f"http://127.0.0.1:{args.http}"
    srv = ThreadingHTTPServer(("127.0.0.1", args.http), Handler)
    print(f"AMR dashboard: {url}   (Ctrl+C to stop)")
    if not args.no_browser:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
