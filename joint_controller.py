"""
joint_controller.py
-------------------
Mirobot 6축 관절/직교좌표 실시간 조종 GUI.

실행:
  python joint_controller.py

탭 구성:
  - [관절 (Joint)]  : J1~J6 각도 조정 → M21 명령
  - [직교좌표 (XYZ)] : X Y Z Rx Ry Rz 조정 → M20 명령
"""

import re
import threading
import time
from datetime import datetime

import serial
import serial.tools.list_ports
import tkinter as tk
from tkinter import messagebox, scrolledtext, ttk

# ──────────────────────────────────────
# 설정값
# ──────────────────────────────────────
SERIAL_PORT     = "COM6"
SERIAL_BAUD     = 115200
DEBOUNCE_MS     = 150
STATUS_INTERVAL = 1.5
LOG_MAX_LINES   = 200

# 관절 이름, 최솟값, 최댓값
JOINT_LIMITS = [
    ("J1", -160,  160),
    ("J2",  -30,   90),
    ("J3",  -80,   80),
    ("J4", -160,  160),
    ("J5",  -80,   90),
    ("J6", -160,  160),
]

# 직교좌표 이름, 최솟값, 최댓값, 단위
CART_LIMITS = [
    ("X",  -200, 200, "mm"),
    ("Y",  -200, 200, "mm"),
    ("Z",  -100, 250, "mm"),
    ("Rx", -180, 180, "°"),
    ("Ry",  -90,  90, "°"),
    ("Rz", -180, 180, "°"),
]

STATE_COLORS = {
    "Idle":    "#00aa44",
    "Run":     "#e6a800",
    "Alarm":   "#cc2200",
    "Home":    "#0066cc",
    "Unknown": "#888888",
}


# ──────────────────────────────────────
# 시리얼 통신
# ──────────────────────────────────────
class MirobotSerial:
    def __init__(self, port=SERIAL_PORT, baud=SERIAL_BAUD):
        self.port = port
        self.baud = baud
        self.ser: serial.Serial | None = None
        self.connected = False
        self.lock = threading.Lock()

        self.state = "Unknown"
        self.angles = [0.0] * 7
        self.coordinates = [0.0] * 6
        self.pump_pwm = 0
        self.valve_pwm = 0

        self.on_log: callable | None = None

    def _log(self, direction: str, text: str):
        if self.on_log:
            self.on_log(direction, text.strip() if text.strip() else "(응답 없음)")

    def find_port(self) -> str | None:
        for p in serial.tools.list_ports.comports():
            if "USB" in p.description or "CH340" in p.description:
                return p.device
        return None

    def connect(self, port: str | None = None) -> bool:
        try:
            target = port or self.find_port() or self.port
            self.ser = serial.Serial(target, self.baud, timeout=2)
            time.sleep(1.5)
            self.ser.reset_input_buffer()
            self.connected = True
            self.port = target
            return True
        except Exception as e:
            self._log("ERR", str(e))
            return False

    def disconnect(self):
        if self.ser and self.ser.is_open:
            self.ser.close()
        self.connected = False

    def send(self, cmd: str, wait: float = 0.5) -> str:
        if not self.connected or self.ser is None:
            return ""
        with self.lock:
            try:
                self.ser.reset_input_buffer()
                self._log("TX", cmd)
                self.ser.write(f"{cmd}\r\n".encode("ascii"))

                deadline = time.time() + wait
                while time.time() < deadline:
                    if self.ser.in_waiting:
                        time.sleep(0.05)
                        break
                    time.sleep(0.02)

                raw = self.ser.read(self.ser.in_waiting)
                resp = raw.decode("utf-8", errors="ignore").strip()
                self._log("RX", resp)
                return resp
            except Exception as e:
                self._log("ERR", str(e))
                return ""

    # ── 관절 이동 (M21) ─────────────────
    def go_to_axis(self, j1, j2, j3, j4, j5, j6, speed: int = 1500) -> str:
        cmd = (
            f"M21 G90 G01 "
            f"X{j1:.2f} Y{j2:.2f} Z{j3:.2f} "
            f"A{j4:.2f} B{j5:.2f} C{j6:.2f} "
            f"F{speed}"
        )
        return self.send(cmd, wait=0.2)

    def go_to_zero(self) -> str:
        return self.go_to_axis(0, 0, 0, 0, 0, 0)

    # ── 직교좌표 이동 (M20) ─────────────
    def go_to_cartesian(self, x, y, z, rx, ry, rz, speed: int = 1500) -> str:
        """
        직교좌표계로 직선 이동.
        X Y Z: 위치 (mm), Rx Ry Rz: 자세 (도)
        """
        cmd = (
            f"M20 G90 G01 "
            f"X{x:.2f} Y{y:.2f} Z{z:.2f} "
            f"A{rx:.2f} B{ry:.2f} C{rz:.2f} "
            f"F{speed}"
        )
        return self.send(cmd, wait=0.2)

    def home(self) -> str:
        self.send("$X", wait=0.3)
        return self.send("$HH", wait=0.3)

    def grip(self, pwm: int = 1000) -> str:
        return self.send(f"M3S{pwm}", wait=0.5)

    def release(self) -> str:
        self.send("M7", wait=0.4)
        return self.send("M3S0", wait=0.4)

    def update_status(self) -> bool:
        resp = self.send("?", wait=0.5)
        return self._parse(resp)

    def _parse(self, resp: str) -> bool:
        if not resp:
            return False
        try:
            m = re.search(r"<(\w+),", resp)
            if m:
                self.state = m.group(1)

            m = re.search(r"Angle\(ABCDXYZ\):([\d.\-,]+)", resp)
            if m:
                vals = [float(v) for v in m.group(1).split(",") if v.strip()]
                self.angles = (vals + [0.0] * 7)[:7]

            m = re.search(r"Cartesian coordinate\(XYZ RxRyRz\):([\d.\-,]+)", resp)
            if m:
                vals = [float(v) for v in m.group(1).split(",") if v.strip()]
                self.coordinates = (vals + [0.0] * 6)[:6]

            m = re.search(r"Pump PWM:(\d+)", resp)
            if m:
                self.pump_pwm = int(m.group(1))

            m = re.search(r"Valve PWM:(\d+)", resp)
            if m:
                self.valve_pwm = int(m.group(1))

            return True
        except Exception:
            return False


# ──────────────────────────────────────
# GUI
# ──────────────────────────────────────
class JointControlApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("Mirobot 관절 제어")
        self.root.resizable(True, True)

        self.robot = MirobotSerial()
        self.robot.on_log = self._append_log

        self._joint_debounce_id: str | None = None
        self._cart_debounce_id:  str | None = None
        self._status_running = False

        self._build_ui()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    # ── UI 구성 ─────────────────────────
    def _build_ui(self):
        pad = {"padx": 8, "pady": 4}

        # ── 연결 프레임 ──────────────────
        conn_frame = ttk.LabelFrame(self.root, text="시리얼 연결")
        conn_frame.grid(row=0, column=0, columnspan=2, sticky="ew", **pad)

        ttk.Label(conn_frame, text="포트:").grid(row=0, column=0, **pad)
        self.port_var = tk.StringVar(value=SERIAL_PORT)
        ttk.Entry(conn_frame, textvariable=self.port_var, width=8).grid(row=0, column=1, **pad)

        ttk.Button(conn_frame, text="스캔", command=self._scan_ports, width=5).grid(
            row=0, column=2, **pad
        )
        self.conn_btn = ttk.Button(conn_frame, text="연결", command=self._toggle_connect)
        self.conn_btn.grid(row=0, column=3, **pad)

        self.conn_label = ttk.Label(conn_frame, text="● 미연결", foreground="red",
                                    font=("", 10, "bold"))
        self.conn_label.grid(row=0, column=4, **pad)

        self.state_label = ttk.Label(conn_frame, text="  Unknown  ",
                                     background="#888888", foreground="white",
                                     font=("", 10, "bold"), relief="flat", padding=(6, 2))
        self.state_label.grid(row=0, column=5, padx=(12, 8), pady=4)

        # ── Notebook (탭) ────────────────
        self.notebook = ttk.Notebook(self.root)
        self.notebook.grid(row=1, column=0, sticky="nsew", **pad)

        self._build_joint_tab()
        self._build_cart_tab()

        # ── 버튼 패널 ────────────────────
        btn_frame = ttk.LabelFrame(self.root, text="제어")
        btn_frame.grid(row=1, column=1, sticky="nsew", **pad)
        self._build_btn_panel(btn_frame)

        # ── 로봇 상태 표시 ────────────────
        status_frame = ttk.LabelFrame(self.root, text="로봇 상태")
        status_frame.grid(row=2, column=0, columnspan=2, sticky="ew", **pad)

        self.status_var = tk.StringVar(value="미연결")
        ttk.Label(status_frame, textvariable=self.status_var, anchor="w",
                  font=("Consolas", 9)).grid(row=0, column=0, sticky="ew", padx=6, pady=4)
        status_frame.columnconfigure(0, weight=1)

        # ── Raw 명령 입력 ─────────────────
        raw_frame = ttk.LabelFrame(self.root, text="Raw 명령 (GCode 직접 입력)")
        raw_frame.grid(row=3, column=0, columnspan=2, sticky="ew", **pad)

        self.raw_var = tk.StringVar()
        raw_entry = ttk.Entry(raw_frame, textvariable=self.raw_var,
                              font=("Consolas", 10), width=50)
        raw_entry.grid(row=0, column=0, padx=6, pady=4, sticky="ew")
        raw_entry.bind("<Return>", self._send_raw)
        ttk.Button(raw_frame, text="전송", command=self._send_raw, width=6).grid(
            row=0, column=1, padx=(0, 6), pady=4
        )
        raw_frame.columnconfigure(0, weight=1)

        # ── 통신 로그 ─────────────────────
        log_frame = ttk.LabelFrame(self.root, text="통신 로그 (TX / RX)")
        log_frame.grid(row=4, column=0, columnspan=2, sticky="nsew", padx=8, pady=(4, 8))
        self.root.rowconfigure(4, weight=1)
        self.root.columnconfigure(0, weight=1)

        self.log_text = scrolledtext.ScrolledText(
            log_frame, height=10, font=("Consolas", 9), state="disabled", wrap="word"
        )
        self.log_text.grid(row=0, column=0, sticky="nsew", padx=4, pady=4)
        log_frame.rowconfigure(0, weight=1)
        log_frame.columnconfigure(0, weight=1)

        self.log_text.tag_config("TX",   foreground="#0055cc")
        self.log_text.tag_config("RX",   foreground="#007700")
        self.log_text.tag_config("ERR",  foreground="#cc2200")
        self.log_text.tag_config("INFO", foreground="#888888")

        ttk.Button(log_frame, text="로그 지우기", command=self._clear_log, width=10).grid(
            row=1, column=0, sticky="e", padx=4, pady=(0, 4)
        )

    # ── 관절 탭 ─────────────────────────
    def _build_joint_tab(self):
        tab = ttk.Frame(self.notebook)
        self.notebook.add(tab, text="  관절 (Joint)  ")

        self.joint_vars: list[tk.DoubleVar] = []
        self.angle_labels: list[ttk.Label] = []

        for i, (name, lo, hi) in enumerate(JOINT_LIMITS):
            ttk.Label(tab, text=name, width=4, anchor="e").grid(
                row=i, column=0, padx=(8, 2), pady=4
            )
            var = tk.DoubleVar(value=0.0)
            self.joint_vars.append(var)

            ttk.Scale(
                tab, from_=lo, to=hi, variable=var,
                orient="horizontal", length=340,
                command=self._on_joint_slider,
            ).grid(row=i, column=1, padx=4, pady=4)

            lbl = ttk.Label(tab, text="  0.0°", width=9, anchor="w")
            lbl.grid(row=i, column=2, padx=(2, 4), pady=4)
            self.angle_labels.append(lbl)

            ttk.Label(tab, text=f"[{lo}°~{hi}°]", foreground="gray").grid(
                row=i, column=3, padx=(0, 8), pady=4
            )
            var.trace_add("write", lambda *_, idx=i: self._update_joint_label(idx))

        # 속도
        n = len(JOINT_LIMITS)
        ttk.Label(tab, text="속도", width=4, anchor="e").grid(
            row=n, column=0, padx=(8, 2), pady=6
        )
        self.joint_speed_var = tk.IntVar(value=1500)
        ttk.Scale(tab, from_=200, to=3000, variable=self.joint_speed_var,
                  orient="horizontal", length=340).grid(row=n, column=1, padx=4, pady=6)
        self.joint_speed_label = ttk.Label(tab, text="1500 mm/s", width=10, anchor="w")
        self.joint_speed_label.grid(row=n, column=2, padx=(2, 4))
        self.joint_speed_var.trace_add(
            "write",
            lambda *_: self.joint_speed_label.config(text=f"{self.joint_speed_var.get()} mm/s")
        )

    # ── 직교좌표 탭 ─────────────────────
    def _build_cart_tab(self):
        tab = ttk.Frame(self.notebook)
        self.notebook.add(tab, text="  직교좌표 (XYZ)  ")

        self.cart_vars: list[tk.DoubleVar] = []
        self.cart_labels: list[ttk.Label] = []

        for i, (name, lo, hi, unit) in enumerate(CART_LIMITS):
            ttk.Label(tab, text=name, width=4, anchor="e").grid(
                row=i, column=0, padx=(8, 2), pady=4
            )
            var = tk.DoubleVar(value=0.0)
            self.cart_vars.append(var)

            ttk.Scale(
                tab, from_=lo, to=hi, variable=var,
                orient="horizontal", length=340,
                command=self._on_cart_slider,
            ).grid(row=i, column=1, padx=4, pady=4)

            lbl = ttk.Label(tab, text=f"  0.0{unit}", width=9, anchor="w")
            lbl.grid(row=i, column=2, padx=(2, 4), pady=4)
            self.cart_labels.append(lbl)

            ttk.Label(tab, text=f"[{lo}~{hi}{unit}]", foreground="gray").grid(
                row=i, column=3, padx=(0, 8), pady=4
            )
            var.trace_add("write", lambda *_, idx=i: self._update_cart_label(idx))

        # 속도
        n = len(CART_LIMITS)
        ttk.Label(tab, text="속도", width=4, anchor="e").grid(
            row=n, column=0, padx=(8, 2), pady=6
        )
        self.cart_speed_var = tk.IntVar(value=1500)
        ttk.Scale(tab, from_=200, to=3000, variable=self.cart_speed_var,
                  orient="horizontal", length=340).grid(row=n, column=1, padx=4, pady=6)
        self.cart_speed_label = ttk.Label(tab, text="1500 mm/s", width=10, anchor="w")
        self.cart_speed_label.grid(row=n, column=2, padx=(2, 4))
        self.cart_speed_var.trace_add(
            "write",
            lambda *_: self.cart_speed_label.config(text=f"{self.cart_speed_var.get()} mm/s")
        )

        # 현재 위치 불러오기 버튼
        ttk.Button(
            tab, text="현재 위치 불러오기",
            command=self._load_current_cart,
        ).grid(row=n + 1, column=0, columnspan=4, pady=(8, 4))

    # ── 버튼 패널 ────────────────────────
    def _build_btn_panel(self, frame):
        cfg = {"width": 14, "padding": 6}

        ttk.Button(frame, text="Send (즉시 전송)", command=self._send_active, **cfg).pack(
            fill="x", padx=6, pady=4
        )
        ttk.Separator(frame, orient="horizontal").pack(fill="x", padx=6, pady=2)

        ttk.Button(frame, text="Zero (관절 0도)", command=self._cmd_zero, **cfg).pack(
            fill="x", padx=6, pady=4
        )
        ttk.Button(frame, text="Home (홈잉)", command=self._cmd_home, **cfg).pack(
            fill="x", padx=6, pady=4
        )
        ttk.Separator(frame, orient="horizontal").pack(fill="x", padx=6, pady=2)

        ttk.Button(frame, text="Grip (잡기)",    command=self._cmd_grip,    **cfg).pack(
            fill="x", padx=6, pady=4
        )
        ttk.Button(frame, text="Release (놓기)", command=self._cmd_release, **cfg).pack(
            fill="x", padx=6, pady=4
        )
        ttk.Separator(frame, orient="horizontal").pack(fill="x", padx=6, pady=2)

        ttk.Button(frame, text="Status 갱신", command=self._cmd_status, **cfg).pack(
            fill="x", padx=6, pady=4
        )

    # ── 슬라이더 레이블 갱신 ─────────────
    def _update_joint_label(self, idx: int):
        val = self.joint_vars[idx].get()
        self.angle_labels[idx].config(text=f"{val:+.1f}°")

    def _update_cart_label(self, idx: int):
        val = self.cart_vars[idx].get()
        unit = CART_LIMITS[idx][3]
        self.cart_labels[idx].config(text=f"{val:+.1f}{unit}")

    # ── 슬라이더 디바운스 ────────────────
    def _on_joint_slider(self, _=None):
        if self._joint_debounce_id:
            self.root.after_cancel(self._joint_debounce_id)
        self._joint_debounce_id = self.root.after(DEBOUNCE_MS, self._send_joints)

    def _on_cart_slider(self, _=None):
        if self._cart_debounce_id:
            self.root.after_cancel(self._cart_debounce_id)
        self._cart_debounce_id = self.root.after(DEBOUNCE_MS, self._send_cartesian)

    # ── 명령 전송 ───────────────────────
    def _send_active(self):
        """현재 활성 탭에 맞는 전송 실행."""
        tab_text = self.notebook.tab(self.notebook.select(), "text").strip()
        if "XYZ" in tab_text:
            self._send_cartesian()
        else:
            self._send_joints()

    def _send_joints(self):
        if not self.robot.connected:
            return
        angles = [v.get() for v in self.joint_vars]
        speed  = self.joint_speed_var.get()
        threading.Thread(
            target=self.robot.go_to_axis,
            args=(*angles, speed),
            daemon=True,
        ).start()

    def _send_cartesian(self):
        if not self.robot.connected:
            return
        coords = [v.get() for v in self.cart_vars]   # x, y, z, rx, ry, rz
        speed  = self.cart_speed_var.get()
        threading.Thread(
            target=self.robot.go_to_cartesian,
            args=(*coords, speed),
            daemon=True,
        ).start()

    def _load_current_cart(self):
        """Status에서 읽은 현재 직교좌표로 슬라이더를 동기화."""
        coords = self.robot.coordinates
        for i, var in enumerate(self.cart_vars):
            lo = CART_LIMITS[i][1]
            hi = CART_LIMITS[i][2]
            val = max(lo, min(hi, coords[i]))
            var.set(val)
        self._append_log("INFO", "현재 위치를 슬라이더에 불러옴")

    def _send_raw(self, _event=None):
        if not self._check_connected():
            return
        cmd = self.raw_var.get().strip()
        if not cmd:
            return
        self.raw_var.set("")
        threading.Thread(target=self.robot.send, args=(cmd, 0.5), daemon=True).start()

    def _cmd_zero(self):
        if not self._check_connected():
            return
        for v in self.joint_vars:
            v.set(0.0)
        threading.Thread(target=self.robot.go_to_zero, daemon=True).start()

    def _cmd_home(self):
        if not self._check_connected():
            return
        threading.Thread(target=self._home_with_feedback, daemon=True).start()

    def _home_with_feedback(self):
        self._append_log("INFO", "홈잉 시작 ($X + $HH)")
        self.robot.home()
        for _ in range(60):
            time.sleep(1)
            self.robot.update_status()
            self.root.after(0, self._refresh_status_ui)
            if self.robot.state == "Idle":
                self._append_log("INFO", "홈잉 완료 — Idle")
                return
        self._append_log("ERR", "홈잉 타임아웃")

    def _cmd_grip(self):
        if not self._check_connected():
            return
        threading.Thread(target=self.robot.grip, daemon=True).start()

    def _cmd_release(self):
        if not self._check_connected():
            return
        threading.Thread(target=self.robot.release, daemon=True).start()

    def _cmd_status(self):
        if not self._check_connected():
            return
        threading.Thread(target=self._fetch_status, daemon=True).start()

    def _fetch_status(self):
        self.robot.update_status()
        self.root.after(0, self._refresh_status_ui)

    # ── 연결 토글 ───────────────────────
    def _toggle_connect(self):
        if self.robot.connected:
            self._status_running = False
            self.robot.disconnect()
            self.conn_label.config(text="● 미연결", foreground="red")
            self.conn_btn.config(text="연결")
            self.state_label.config(text="  Unknown  ", background="#888888")
            self._append_log("INFO", "연결 해제")
        else:
            port = self.port_var.get().strip() or None
            self._append_log("INFO", f"연결 시도: {port or SERIAL_PORT}")
            ok = self.robot.connect(port)
            if ok:
                self.conn_label.config(text=f"● 연결됨 ({self.robot.port})", foreground="green")
                self.conn_btn.config(text="해제")
                self._append_log("INFO", f"연결 성공: {self.robot.port}")
                self._start_auto_status()
            else:
                messagebox.showerror("연결 실패", f"포트 {self.port_var.get()} 에 연결할 수 없습니다.")

    def _start_auto_status(self):
        self._status_running = True

        def _loop():
            while self._status_running and self.robot.connected:
                try:
                    self.robot.update_status()
                    self.root.after(0, self._refresh_status_ui)
                except Exception as e:
                    self._append_log("ERR", f"상태 루프 예외: {e}")
                time.sleep(STATUS_INTERVAL)

        threading.Thread(target=_loop, daemon=True).start()

    # ── 상태 UI 갱신 ────────────────────
    def _refresh_status_ui(self):
        r = self.robot
        color = STATE_COLORS.get(r.state, "#888888")
        self.state_label.config(text=f"  {r.state}  ", background=color)

        angles_str = "  ".join(
            f"{n}:{r.angles[i]:+6.1f}°" for i, (n, *_) in enumerate(JOINT_LIMITS)
        )
        coords = r.coordinates
        cart_str = (
            f"X:{coords[0]:+.1f}  Y:{coords[1]:+.1f}  Z:{coords[2]:+.1f}  "
            f"Rx:{coords[3]:+.1f}  Ry:{coords[4]:+.1f}  Rz:{coords[5]:+.1f}"
        )
        self.status_var.set(
            f"상태: {r.state}   pump:{r.pump_pwm}  valve:{r.valve_pwm}\n"
            f"관절: {angles_str}\n"
            f"XYZ : {cart_str}"
        )

    # ── 포트 스캔 ────────────────────────
    def _scan_ports(self):
        ports = serial.tools.list_ports.comports()
        if not ports:
            self._append_log("INFO", "사용 가능한 COM 포트 없음")
            return
        self._append_log("INFO", f"=== COM 포트 목록 ({len(ports)}개) ===")
        for p in sorted(ports, key=lambda x: x.device):
            self._append_log("INFO", f"  {p.device:6s} | {p.description}")

    # ── 로그 ─────────────────────────────
    def _append_log(self, direction: str, text: str):
        def _write():
            ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
            self.log_text.config(state="normal")
            lines = int(self.log_text.index("end-1c").split(".")[0])
            if lines > LOG_MAX_LINES:
                self.log_text.delete("1.0", f"{lines - LOG_MAX_LINES}.0")
            prefix = {"TX": "▶ TX", "RX": "◀ RX", "ERR": "✗ ERR", "INFO": "  INF"}.get(
                direction, direction
            )
            self.log_text.insert("end", f"[{ts}] {prefix}: {text}\n", direction)
            self.log_text.see("end")
            self.log_text.config(state="disabled")
        self.root.after(0, _write)

    def _clear_log(self):
        self.log_text.config(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.config(state="disabled")

    # ── 유틸 ────────────────────────────
    def _check_connected(self) -> bool:
        if not self.robot.connected:
            messagebox.showwarning("미연결", "먼저 시리얼 포트에 연결하세요.")
            return False
        return True

    def _on_close(self):
        self._status_running = False
        if self.robot.connected:
            self.robot.disconnect()
        self.root.destroy()


# ──────────────────────────────────────
# 진입점
# ──────────────────────────────────────
def main():
    root = tk.Tk()
    app = JointControlApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
