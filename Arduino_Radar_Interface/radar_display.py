import tkinter as tk
from tkinter import messagebox
from collections import deque
import serial
import threading
import queue
import math
import time

try:
    import winsound          # Windows only; other systems fall back to bell
except ImportError:
    winsound = None

# =========================================================
#  SMART RADAR  |  Equations of Motion
#  Arduino + HC-SR04 + SG90
#  Arduino sends lines like:  ms,angle,distance_cm
#
#     (1)  v = u + at
#     (2)  s = ut + 1/2 a t^2
#     (3)  v^2 = u^2 + 2as
# =========================================================

BAUD_RATE = 9600
MAX_DISTANCE = 150          # cm, same as the Arduino sketch

# ---- Physics settings ----
SOUND_SPEED = 343.0     # m/s
DEADBAND_CM = 0.5       # ignore changes smaller than sensor noise
VEL_WINDOW = 0.3        # s, min time between two readings used for v = Δd/Δt
MAX_DT = 1.5            # s, a longer gap (object lost) restarts the checkpoint
SMOOTH = 0.4            # exponential smoothing of velocity
MIN_T = 0.5             # s, min motion time before a is shown (small t = noisy a)
PANEL_REFRESH = 0.3     # s, how often the equation numbers update

# ---- Visual / sound settings ----
BLIP_LIFE = 8.0         # s, time for a radar blip to fade out
DANGER_CM = 30          # proximity alert zone radius
BEEP_RANGE_CM = 100     # proximity beeps start inside this distance
TRAIL_LIFE = 8.0        # s, how long a tracking trail stays visible

# ---- Deep-ocean palette (all blues) ----
BG = "#030a1c"
CANVAS_BG = "#020818"
PANEL = "#08183a"
PANEL_2 = "#0c2350"
BLUE = "#2aa8ff"
DARK_BLUE = "#14518f"
SKY = "#9be8ff"
ICE = "#e8f6ff"
STEEL = "#6f8fb8"

HUD = "Consolas"

data_queue = queue.Queue()
radar_points = {}       # angle -> distance
radar_age = {}          # angle -> timestamp of last detection
trace = deque(maxlen=120)    # velocity history for live graph
trail = deque(maxlen=40)     # (angle, distance, time) of the tracked object
arduino = None
running = False

current_angle = 90
current_distance = -1
sweep_dir = 1
last_angle = 90
next_trail_sample = 0.0
next_beep = 0.0
next_panel = 0.0
last_row_time = 0.0
sound_on = True
beep_busy = False
hold = False            # True = measurement stopped, results stay on screen
auto_mode = True        # the sketch's movement time starts / stops the measurement
in_motion = False       # True while the sketch says the object is moving
held_view = None        # frozen copy of the numbers shown after a movement ends
prev_move = 0.0         # previous time_s from the sketch (0 = not moving)
last_ard_t = 0.0        # Arduino time of the last row
snaps = deque(maxlen=80)  # recent (arduino_time, physics copy) for the end-of-move freeze
STOP_DELAY = 1.0        # s, same as STOP_DELAY_MS in the sketch


def mix(c1, c2, f):
    """Blend two hex colours (f=0 -> c1, f=1 -> c2)."""
    f = max(0.0, min(1.0, f))
    a = [int(c1[i:i + 2], 16) for i in (1, 3, 5)]
    b = [int(c2[i:i + 2], 16) for i in (1, 3, 5)]
    return "#%02x%02x%02x" % tuple(int(a[i] + (b[i] - a[i]) * f)
                                   for i in range(3))


root = tk.Tk()
root.title("SMART RADAR | Intelligent Systems")
root.geometry("1020x900")
root.minsize(930, 830)
root.configure(bg=BG)


# =========================
# Sound
# =========================

def beep(freq, ms):
    """Non-blocking beep (winsound on Windows, bell elsewhere)."""
    global beep_busy
    if not sound_on or beep_busy:
        return
    if winsound:
        def run():
            global beep_busy
            beep_busy = True
            try:
                winsound.Beep(int(freq), int(ms))
            except RuntimeError:
                pass
            beep_busy = False
        threading.Thread(target=run, daemon=True).start()
    else:
        root.bell()


# =========================
# Helpers: cards, buttons, rolling numbers
# =========================

def make_card(parent):
    outer = tk.Frame(parent, bg=PANEL)
    tk.Frame(outer, bg=BLUE, width=4).pack(side="left", fill="y")
    inner = tk.Frame(outer, bg=PANEL, padx=14, pady=10)
    inner.pack(side="left", fill="both", expand=True)
    return outer, inner


def style_button(btn, base, hover):
    btn.bind("<Enter>", lambda e: btn.config(bg=hover))
    btn.bind("<Leave>", lambda e: btn.config(bg=base))


class Rolling:
    """A label whose number smoothly rolls toward its new value."""

    def __init__(self, label, fmt, placeholder):
        self.label = label
        self.fmt = fmt
        self.placeholder = placeholder
        self.target = None
        self.shown = None
        self.text = None

    def _write(self, text):
        if text != self.text:
            self.text = text
            self.label.config(text=text)

    def set(self, value):
        self.target = value

    def clear(self):
        self.target = None
        self.shown = None
        self._write(self.placeholder)

    def show(self, text):
        self.target = None
        self.shown = None
        self._write(text)

    def tick(self):
        if self.target is None:
            return
        if self.shown is None:
            self.shown = self.target
        else:
            self.shown += (self.target - self.shown) * 0.35
            if abs(self.target - self.shown) < 1e-4:
                self.shown = self.target
        self._write(self.fmt.format(self.shown))


# =========================
# Header
# =========================

header = tk.Frame(root, bg=BG)
header.pack(fill="x", padx=20, pady=(14, 6))

logo = tk.Canvas(header, width=54, height=54, bg=BG, highlightthickness=0)
logo.pack(side="left")
logo.create_oval(5, 5, 49, 49, outline=DARK_BLUE, width=2)
logo.create_oval(15, 15, 39, 39, outline=BLUE, width=2)
logo.create_line(27, 27, 46, 13, fill=SKY, width=3)
logo.create_oval(24, 24, 30, 30, fill=SKY, outline="")

title_box = tk.Frame(header, bg=BG)
title_box.pack(side="left", padx=12)
tk.Label(title_box, text="SMART RADAR", font=(HUD, 24, "bold"),
         fg=SKY, bg=BG).pack(anchor="w")
tk.Label(title_box, text="ULTRASONIC RADAR  ·  KINEMATICS LAB",
         font=(HUD, 9, "bold"), fg=BLUE, bg=BG).pack(anchor="w")

status_box = tk.Frame(header, bg=BG)
status_box.pack(side="right")
status_dot = tk.Label(status_box, text="●", fg=STEEL, bg=BG, font=(HUD, 14))
status_dot.pack(side="left")
status_label = tk.Label(status_box, text="STANDBY", fg=STEEL, bg=BG,
                        font=(HUD, 11, "bold"))
status_label.pack(side="left", padx=(4, 12))
clock_label = tk.Label(status_box, text="--:--:--", fg=ICE, bg=BG,
                       font=(HUD, 11))
clock_label.pack(side="left")

# =========================
# Connection Panel
# =========================

conn_outer, connection = make_card(root)
conn_outer.pack(fill="x", padx=20, pady=5)

tk.Label(connection, text="ARDUINO PORT", fg=BLUE, bg=PANEL,
         font=(HUD, 10, "bold")).pack(side="left")

port_entry = tk.Entry(connection, width=10, font=(HUD, 12, "bold"),
                      bg=PANEL_2, fg=SKY, insertbackground=SKY,
                      relief="flat", justify="center")
port_entry.insert(0, "COM3")
port_entry.pack(side="left", padx=10, ipady=3)

link_label = tk.Label(connection, text="LINK: DOWN", fg=STEEL, bg=PANEL,
                      font=(HUD, 10, "bold"))
link_label.pack(side="left", padx=15)

tk.Label(connection, text=f"BAUD {BAUD_RATE}", fg=DARK_BLUE, bg=PANEL,
         font=(HUD, 10, "bold")).pack(side="right")

# =========================
# Equations of Motion Panel
# =========================

phys_outer, physics_frame = make_card(root)
phys_outer.pack(fill="x", padx=20, pady=(8, 0))

tk.Label(physics_frame, text="▍EQUATIONS OF MOTION  //  LIVE FROM SENSOR",
         fg=SKY, bg=PANEL, font=(HUD, 11, "bold")).grid(
    row=0, column=0, columnspan=6, sticky="w", pady=(0, 6))


def make_phys(col, title, initial):
    physics_frame.grid_columnconfigure(col, weight=1)
    tk.Label(physics_frame, text=title, fg=BLUE, bg=PANEL,
             font=(HUD, 8, "bold")).grid(row=1, column=col)
    lbl = tk.Label(physics_frame, text=initial, fg=ICE, bg=PANEL,
                   font=(HUD, 14, "bold"))
    lbl.grid(row=2, column=col, pady=(0, 6))
    return lbl


u_value = make_phys(0, "u  INITIAL VEL", "-- m/s")
v_value = make_phys(1, "v  FINAL VEL", "-- m/s")
a_value = make_phys(2, "a  ACCEL", "-- m/s²")
t_value = make_phys(3, "t  MOVE TIME", "-- s")
s_value = make_phys(4, "s  DISPLACEMENT", "-- m")
path_value = make_phys(5, "TOTAL PATH", "-- m")

EQ_FONT = (HUD, 10)


def make_eq_label(row, text):
    lbl = tk.Label(physics_frame, text=text, fg=ICE, bg=PANEL,
                   font=EQ_FONT, anchor="w", justify="left")
    lbl.grid(row=row, column=0, columnspan=6, sticky="w", pady=1)
    return lbl


EQ1_IDLE = "(1) v = u + at     : waiting for data..."
EQ2_IDLE = "(2) s = ut + ½at²  : waiting for data..."
EQ3_IDLE = "(3) v² = u² + 2as  : waiting for data..."

eq1_label = make_eq_label(3, EQ1_IDLE)
eq2_label = make_eq_label(4, EQ2_IDLE)
eq3_label = make_eq_label(5, EQ3_IDLE)

info_label = tk.Label(physics_frame, text="", fg=SKY, bg=PANEL,
                      font=(HUD, 10), anchor="w")
info_label.grid(row=6, column=0, columnspan=6, sticky="w", pady=(4, 0))

# =========================
# Main Content
# =========================

content = tk.Frame(root, bg=BG)
content.pack(fill="both", expand=True, padx=20, pady=10)

canvas = tk.Canvas(content, bg=CANVAS_BG, highlightthickness=1,
                   highlightbackground=DARK_BLUE)
canvas.pack(side="left", fill="both", expand=True)

side_outer, info = make_card(content)
side_outer.configure(width=240)
side_outer.pack(side="right", fill="y", padx=(12, 0))
side_outer.pack_propagate(False)


def make_info(title, initial):
    tk.Label(info, text=title, fg=BLUE, bg=PANEL,
             font=(HUD, 9, "bold")).pack(pady=(12, 0))
    label = tk.Label(info, text=initial, fg=SKY, bg=PANEL,
                     font=(HUD, 20, "bold"))
    label.pack()
    return label


angle_value = make_info("ANGLE", "-- °")
distance_value = make_info("DISTANCE", "-- cm")
objects_value = make_info("DETECTIONS", "0")

tk.Label(info, text="VELOCITY TRACE  v(t)", fg=BLUE, bg=PANEL,
         font=(HUD, 9, "bold")).pack(pady=(16, 4))
trace_canvas = tk.Canvas(info, width=200, height=90, bg=CANVAS_BG,
                         highlightthickness=1, highlightbackground=DARK_BLUE)
trace_canvas.pack()

tk.Label(info, text="PHYSICS PROJECT", fg=DARK_BLUE, bg=PANEL,
         font=(HUD, 9, "bold")).pack(side="bottom", pady=8)

# ---- rolling-number wrappers ----
r_u = Rolling(u_value, "{:+.3f} m/s", "-- m/s")
r_v = Rolling(v_value, "{:+.3f} m/s", "-- m/s")
r_a = Rolling(a_value, "{:+.3f} m/s²", "-- m/s²")
r_t = Rolling(t_value, "{:.2f} s", "-- s")
r_s = Rolling(s_value, "{:+.3f} m", "-- m")
r_path = Rolling(path_value, "{:.3f} m", "-- m")
r_angle = Rolling(angle_value, "{:.0f} °", "-- °")
r_dist = Rolling(distance_value, "{:.1f} cm", "-- cm")
r_obj = Rolling(objects_value, "{:.0f}", "0")
rollers = [r_u, r_v, r_a, r_t, r_s, r_path, r_angle, r_dist, r_obj]
r_obj.set(0)

# =========================
# Physics Engine
# =========================
# Sign convention: positive = moving AWAY from sensor,
#                  negative = moving TOWARD the sensor.

physics = {
    "last": {},       # angle -> (timestamp, distance_cm)
    "v": 0.0,
    "v_time": None,
    "u": None,
    "t0": None,
    "t": 0.0,
    "s": 0.0,
    "path": 0.0,
    "fresh": True,    # True = next velocity is not smoothed with an old one
}


def reset_physics():
    global hold, in_motion, held_view
    hold = False
    in_motion = False
    held_view = None
    snaps.clear()
    hold_button.config(text="HOLD RESULT")
    physics.update(last={}, v=0.0, v_time=None, u=None, t0=None,
                   t=0.0, s=0.0, path=0.0, fresh=True)
    trace.clear()


def process_physics(angle, dist_cm, t):
    """t = Arduino time in seconds (from millis()), so timing is exact."""
    if hold or not (0 < dist_cm <= MAX_DISTANCE):
        return

    ref = physics["last"].get(angle)
    if ref is None or t < ref[0] or t - ref[0] > MAX_DT:
        physics["last"][angle] = (t, dist_cm)      # new checkpoint
        physics["fresh"] = True
        return

    dt = t - ref[0]
    if dt < VEL_WINDOW:                            # wait for a longer window
        return
    physics["last"][angle] = (t, dist_cm)

    dd = dist_cm - ref[1]
    if abs(dd) < DEADBAND_CM:
        dd = 0.0

    v_raw = (dd / 100.0) / dt                      # v = Δd / Δt
    if physics["v_time"] is None or physics["fresh"]:
        new_v = v_raw
        physics["fresh"] = False
    else:
        new_v = SMOOTH * v_raw + (1 - SMOOTH) * physics["v"]

    if physics["u"] is None:                       # first velocity = u
        physics["u"] = new_v
        physics["t0"] = ref[0]                     # time counts from the first reading
        physics["s"] = dd / 100.0
        physics["path"] = abs(dd) / 100.0
    else:
        physics["s"] += dd / 100.0
        physics["path"] += abs(dd) / 100.0

    physics["v"] = new_v
    physics["v_time"] = t
    physics["t"] = t - physics["t0"]
    trace.append(new_v)


def reset_motion():
    """New measurement: current velocity becomes u, clock restarts."""
    global hold, in_motion, held_view
    hold = False
    in_motion = True
    held_view = None
    snaps.clear()
    hold_button.config(text="HOLD RESULT")
    if physics["v_time"] is None:
        return
    physics["u"] = physics["v"]
    physics["t0"] = physics["v_time"]
    physics["t"] = 0.0
    physics["s"] = 0.0
    physics["path"] = 0.0


def start_motion():
    """The sketch says the object started moving: begin a fresh measurement."""
    global in_motion
    reset_physics()
    in_motion = True


def end_motion(ard_t, delay):
    """The sketch says the movement ended: freeze the numbers as they were
    when the object really stopped (the sketch needs STOP_DELAY to be sure)."""
    global in_motion, hold, held_view
    if not in_motion:
        return
    in_motion = False
    chosen = None
    for st, snap in snaps:
        if st <= ard_t - delay:
            chosen = snap
    if chosen is None and snaps:
        chosen = snaps[0][1]
    if chosen is None:
        return
    held_view = chosen
    hold = True
    hold_button.config(text="RESUME")


def object_seen():
    """True while the sketch is sending rows for a locked object."""
    return bool(last_row_time) and time.time() - last_row_time < 1.0 \
        and current_distance > 0


def object_line():
    """Live reading of the object the sketch is locked on."""
    if object_seen():
        return f"OBJECT DETECTED   {current_distance:.1f} cm  @ {current_angle}°"
    return "SEARCHING for an object..."


def info_text(extra=""):
    """Bottom line of the panel: the object's reading + the state of the result."""
    if held_view is not None:
        h = held_view
        return (f"RESULT FROZEN  (object stopped at {h.get('dist', 0):.1f} cm, "
                f"{h.get('angle', 0)}°)   |   {object_line()}")
    if hold:
        return f"RESULT HELD   |   {object_line()}"
    return object_line() + (f"   |   {extra}" if extra else "")


def show_waiting():
    for r in (r_u, r_v, r_a, r_t, r_s, r_path):
        r.clear()
    eq1_label.config(text="(1) v = u + at     : waiting for movement...")
    eq2_label.config(text="(2) s = ut + ½at²  : waiting for movement...")
    eq3_label.config(text="(3) v² = u² + 2as  : waiting for movement...")
    info_label.config(text=info_text("still - waiting for movement"
                                     if object_seen() else ""))


def update_physics_panel():
    if auto_mode and not in_motion and not hold and held_view is None:
        show_waiting()
        return

    view = held_view if held_view is not None else physics
    u = view["u"]
    if u is None:
        return

    v = view["v"]
    t = view["t"]
    s = view["s"]

    r_u.set(u)
    r_v.set(v)
    r_t.set(t)
    r_s.set(s)
    r_path.set(view["path"])

    if t < MIN_T:
        r_a.clear()
        eq1_label.config(text="(1) v = u + at     : collecting data...")
        eq2_label.config(text="(2) s = ut + ½at²  : collecting data...")
        eq3_label.config(text="(3) v² = u² + 2as  : collecting data...")
        info_label.config(text=info_text("MOVING - collecting data"))
        return

    # (1) v = u + at  ->  a = (v - u) / t
    a = (v - u) / t
    r_a.set(a)
    eq1_label.config(
        text=f"(1) v = u + at     : a = (v-u)/t = ({v:+.3f} - {u:+.3f}) / "
             f"{t:.2f} = {a:+.3f} m/s²")

    # (2) s = ut + ½at²
    s_calc = u * t + 0.5 * a * t * t
    eq2_label.config(
        text=f"(2) s = ut + ½at²  : {u:+.3f}×{t:.2f} + ½×{a:+.3f}×{t:.2f}² "
             f"= {s_calc:+.3f} m  | measured s = {s:+.3f} m "
             f"(error {abs(s_calc - s) * 100:.1f} cm)")

    # (3) v² = u² + 2as
    v2_calc = u * u + 2 * a * s
    eq3_label.config(
        text=f"(3) v² = u² + 2as  : {u:+.3f}² + 2×{a:+.3f}×{s:+.3f} "
             f"= {v2_calc:.4f}  | measured v² = {v * v:.4f} (m/s)²")

    info_label.config(
        text=info_text(f"MOVING   |   next 1 s (eq. 2): ≈ {u + 0.5 * a:+.3f} m"))


# =========================
# Drawing
# =========================

def draw_trace():
    c = trace_canvas
    c.delete("all")
    w, h = 200, 90
    c.create_line(0, h / 2, w, h / 2, fill=DARK_BLUE, dash=(3, 3))
    if len(trace) < 2:
        c.create_text(w / 2, h / 2 - 10, text="no data", fill=STEEL,
                      font=(HUD, 8))
        return
    peak = max(0.1, max(abs(x) for x in trace))
    step = w / (trace.maxlen - 1)
    offset = trace.maxlen - len(trace)
    pts = []
    for i, val in enumerate(trace):
        pts += [(i + offset) * step, h / 2 - (val / peak) * (h / 2 - 8)]
    c.create_line(*pts, fill=SKY, width=2, smooth=True)
    c.create_text(4, 4, anchor="nw", text=f"±{peak:.2f} m/s",
                  fill=STEEL, font=(HUD, 7))


def danger_active(now):
    """True if a fresh detection is inside the danger zone."""
    for a, d in radar_points.items():
        if 0 < d <= DANGER_CM and now - radar_age.get(a, 0) < 1.5:
            return True
    return False


def draw_radar():
    canvas.delete("all")

    width = canvas.winfo_width()
    height = canvas.winfo_height()
    if width < 100 or height < 100:
        return

    now = time.time()
    pulse = (math.sin(now * 6) + 1) / 2
    cx = width / 2
    cy = height - 35
    radius = min(width * 0.46, height - 65)

    # --- proximity danger zone (flashes when something is inside) ---
    alert = danger_active(now)
    zr = radius * DANGER_CM / MAX_DISTANCE
    canvas.create_arc(cx - zr, cy - zr, cx + zr, cy + zr, start=0,
                      extent=180, style="pieslice",
                      fill=mix(CANVAS_BG, BLUE, (0.15 + 0.35 * pulse)
                               if alert else 0.07),
                      outline=BLUE if alert else DARK_BLUE, width=2)
    canvas.create_text(cx, cy + 17, text=f"ZONE < {DANGER_CM} cm",
                       fill=SKY if alert else STEEL, font=(HUD, 8, "bold"))

    # --- HUD corner brackets ---
    b = 18
    for (x0, y0, dx, dy) in ((6, 6, 1, 1), (width - 6, 6, -1, 1),
                             (6, height - 6, 1, -1),
                             (width - 6, height - 6, -1, -1)):
        canvas.create_line(x0, y0, x0 + dx * b, y0, fill=BLUE, width=2)
        canvas.create_line(x0, y0, x0, y0 + dy * b, fill=BLUE, width=2)

    canvas.create_text(18, 22, anchor="w", text=f"RANGE {MAX_DISTANCE} cm",
                       fill=BLUE, font=(HUD, 9, "bold"))
    canvas.create_text(width - 18, 22, anchor="e", text="SWEEP 5°-175°",
                       fill=BLUE, font=(HUD, 9, "bold"))

    # --- range rings ---
    for fraction in (0.25, 0.50, 0.75, 1.0):
        r = radius * fraction
        canvas.create_arc(cx - r, cy - r, cx + r, cy + r, start=0,
                          extent=180, style="arc", outline=DARK_BLUE)
        canvas.create_text(cx + 6, cy - r - 9,
                           text=f"{int(MAX_DISTANCE * fraction)}",
                           fill=STEEL, font=(HUD, 8))

    # --- angle spokes ---
    for angle in range(0, 181, 30):
        theta = math.radians(180 - angle)
        canvas.create_line(cx, cy, cx + radius * math.cos(theta),
                           cy - radius * math.sin(theta),
                           fill=mix(CANVAS_BG, DARK_BLUE, 0.7))
        canvas.create_text(cx + (radius + 20) * math.cos(theta),
                           cy - (radius + 20) * math.sin(theta),
                           text=f"{angle}°", fill=BLUE, font=(HUD, 9))

    # --- minor ticks on outer ring ---
    for angle in range(0, 181, 5):
        theta = math.radians(180 - angle)
        r1 = radius - (8 if angle % 10 == 0 else 4)
        canvas.create_line(cx + r1 * math.cos(theta),
                           cy - r1 * math.sin(theta),
                           cx + radius * math.cos(theta),
                           cy - radius * math.sin(theta), fill=DARK_BLUE)

    # --- sonar ping ring ---
    if running:
        phase = (now * 0.6) % 1.0
        pr = radius * phase
        canvas.create_arc(cx - pr, cy - pr, cx + pr, cy + pr, start=0,
                          extent=180, style="arc",
                          outline=mix(CANVAS_BG, BLUE, 1 - phase), width=2)

    # --- sweep trail ---
    steps = 18
    for i in range(steps, 0, -1):
        a = current_angle - sweep_dir * i * 1.5
        if a < 0 or a > 180:
            continue
        theta = math.radians(180 - a)
        canvas.create_line(cx, cy, cx + radius * math.cos(theta),
                           cy - radius * math.sin(theta), width=2,
                           fill=mix(CANVAS_BG, BLUE, (1 - i / steps) * 0.55))

    # --- detections: glowing blips that fade with age ---
    for angle, distance in radar_points.items():
        if not (0 < distance <= MAX_DISTANCE):
            continue
        f = max(0.0, 1 - (now - radar_age.get(angle, 0)) / BLIP_LIFE)
        theta = math.radians(180 - angle)
        r = radius * distance / MAX_DISTANCE
        x = cx + r * math.cos(theta)
        y = cy - r * math.sin(theta)
        size = 3 + 3 * f
        canvas.create_oval(x - size - 4, y - size - 4,
                           x + size + 4, y + size + 4,
                           outline=mix(CANVAS_BG, BLUE, f * 0.7))
        canvas.create_oval(x - size, y - size, x + size, y + size,
                           fill=mix(DARK_BLUE, SKY, f),
                           outline=mix(DARK_BLUE, ICE, f))

    # --- tracking trail of the nearest object, with direction arrow ---
    pts = []
    for a, d, ts in trail:
        age = now - ts
        if age > TRAIL_LIFE:
            continue
        th = math.radians(180 - a)
        rr = radius * d / MAX_DISTANCE
        pts.append((cx + rr * math.cos(th), cy - rr * math.sin(th), age))
    for i in range(1, len(pts)):
        x0, y0, _ = pts[i - 1]
        x1, y1, age1 = pts[i]
        fade = 1 - age1 / TRAIL_LIFE
        last_seg = (i == len(pts) - 1)
        moved = math.hypot(x1 - x0, y1 - y0) > 3
        canvas.create_line(
            x0, y0, x1, y1, width=2,
            fill=mix(CANVAS_BG, SKY, 0.25 + 0.75 * fade),
            arrow=tk.LAST if (last_seg and moved) else None,
            arrowshape=(10, 12, 4))
    if pts:
        canvas.create_text(pts[-1][0] + 12, pts[-1][1] + 14, anchor="w",
                           text="TRACK", fill=SKY, font=(HUD, 8, "bold"))

    # --- main beam ---
    theta = math.radians(180 - current_angle)
    canvas.create_line(cx, cy, cx + radius * math.cos(theta),
                       cy - radius * math.sin(theta), fill=SKY, width=3)

    if 0 < current_distance <= MAX_DISTANCE:
        r = radius * current_distance / MAX_DISTANCE
        canvas.create_text(cx + r * math.cos(theta) + 12,
                           cy - r * math.sin(theta) - 12, anchor="w",
                           text=f"{current_distance:.0f} cm",
                           fill=ICE, font=(HUD, 9, "bold"))

    # --- centre hub ---
    canvas.create_oval(cx - 9, cy - 9, cx + 9, cy + 9, outline=BLUE, width=2)
    canvas.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill=SKY, outline="")

    canvas.create_text(cx, 22, text="LOCK & TRACK",
                       fill=SKY, font=(HUD, 11, "bold"))

    # --- proximity alert banner ---
    if alert:
        canvas.create_text(cx, 46, text="▲  OBJECT TOO CLOSE  ▲",
                           fill=mix(BLUE, ICE, pulse),
                           font=(HUD, 11, "bold"))


# =========================
# Serial Communication
# =========================

def serial_reader():
    global arduino, running

    while running and arduino:
        try:
            line = arduino.readline().decode("utf-8", errors="ignore").strip()
            pc_time = time.time()

            if not line:
                continue
            if not (line[0].isdigit() or line[0] == "-"):
                continue                           # header / text line

            parts = line.split(",")

            move_time = None                       # sketch's movement time (s)
            if len(parts) >= 4:                    # time_s,angle,distance_cm,stamp_ms
                move_time = float(parts[0])
                angle = int(float(parts[1]))
                distance = float(parts[2])
                ard_time = int(parts[3]) / 1000.0  # millis() when measured
            elif len(parts) == 3:                  # time,angle,distance
                t_raw = parts[0].strip()
                if "." in t_raw:                   # 12.345  -> seconds
                    ard_time = float(t_raw)
                else:                              # 12345   -> milliseconds
                    ard_time = int(t_raw) / 1000.0
                angle = int(float(parts[1]))
                distance = float(parts[2])
            elif len(parts) == 2:                  # angle,distance (old format)
                angle = int(parts[0])
                distance = float(parts[1])
                ard_time = pc_time
            else:
                continue

            if 0 <= angle <= 180:
                data_queue.put((angle, distance, pc_time, ard_time, move_time))

        except ValueError:
            print("skipped line:", repr(line))      # shows in the terminal
            continue                               # skip a corrupted line
        except serial.SerialException:
            break


def connect_arduino():
    global arduino, running, prev_move

    if running:
        return

    port = port_entry.get().strip()

    try:
        arduino = serial.Serial(port, BAUD_RATE, timeout=1)
        time.sleep(2)
        arduino.reset_input_buffer()

        running = True
        reset_physics()
        prev_move = 0.0

        threading.Thread(target=serial_reader, daemon=True).start()

        link_label.config(text="LINK: UP", fg=SKY)
        connect_button.config(text="CONNECTED", state="disabled")

    except serial.SerialException as error:
        arduino = None
        messagebox.showerror("Connection Error",
                             f"Cannot connect to Arduino:\n{error}")


def disconnect_arduino():
    global running, arduino

    running = False

    if arduino:
        try:
            arduino.close()
        except serial.SerialException:
            pass

    arduino = None

    link_label.config(text="LINK: DOWN", fg=STEEL)
    connect_button.config(text="CONNECT", state="normal")


# =========================
# Read Incoming Data + animation loop
# =========================

def update_data():
    global current_angle, current_distance, sweep_dir, last_angle
    global next_trail_sample, next_beep, next_panel, last_row_time
    global prev_move, last_ard_t

    while not data_queue.empty():
        try:
            angle, distance, t, ard_t, move_t = data_queue.get_nowait()

            if angle != last_angle:
                new_dir = 1 if angle > last_angle else -1
                if new_dir != sweep_dir:
                    beep(520, 60)            # soft ping at each sweep turn
                sweep_dir = new_dir
                last_angle = angle

            current_angle = angle
            current_distance = distance
            last_row_time = time.time()

            # the sketch's movement time starts / stops the measurement
            if auto_mode and move_t is not None:
                if move_t > 0 and prev_move == 0:
                    start_motion()
                elif move_t == 0 and prev_move > 0:
                    end_motion(ard_t, STOP_DELAY)
            if move_t is not None:
                prev_move = move_t
            last_ard_t = ard_t

            r_angle.set(angle)

            if distance > 0:
                r_dist.set(distance)

                if distance <= MAX_DISTANCE:
                    radar_points[angle] = distance
                    radar_age[angle] = t
                    process_physics(0, distance, ard_t)   # one reference for all angles
                    if in_motion and not hold and physics["u"] is not None:
                        snap = dict(physics)
                        snap["dist"] = distance          # shown with the frozen result
                        snap["angle"] = angle
                        snaps.append((ard_t, snap))
            else:
                r_dist.show("NO ECHO")

            r_obj.set(len(radar_points))

        except queue.Empty:
            break

    now = time.time()

    # object lost while moving (sketch goes silent): freeze what we have
    if auto_mode and in_motion and last_row_time and now - last_row_time > 1.0:
        end_motion(last_ard_t, 0.0)

    # tracking trail: sample the nearest fresh object every 0.2 s
    if running and now >= next_trail_sample:
        next_trail_sample = now + 0.2
        near = [(d, a) for a, d in radar_points.items()
                if 0 < d <= MAX_DISTANCE and now - radar_age.get(a, 0) < 2.0]
        if near:
            d, a = min(near)
            if (not trail or abs(a - trail[-1][0]) >= 1
                    or abs(d - trail[-1][1]) >= 1):
                trail.append((a, d, now))

    # proximity beeps: faster the closer the object is
    if running and 0 < current_distance <= BEEP_RANGE_CM and now >= next_beep:
        next_beep = now + 0.12 + (current_distance / BEEP_RANGE_CM) * 1.0
        beep(1400 if current_distance <= DANGER_CM else 1000, 40)

    # header status (pulsing dot) + clock
    if running:
        pulse = (math.sin(now * 4) + 1) / 2
        status_dot.config(fg=mix(DARK_BLUE, SKY, pulse))
        if now - last_row_time > 1.0:
            status_label.config(text="SEARCHING", fg=STEEL)
        else:
            status_label.config(text="LOCKED", fg=SKY)
    else:
        status_dot.config(fg=STEEL)
        status_label.config(text="STANDBY", fg=STEEL)
    clock_label.config(text=time.strftime("%H:%M:%S"))

    for r in rollers:
        r.tick()

    if now >= next_panel:                          # numbers update slowly
        next_panel = now + PANEL_REFRESH
        update_physics_panel()
    draw_radar()
    draw_trace()

    root.after(50, update_data)


# =========================
# Controls
# =========================

controls = tk.Frame(root, bg=BG)
controls.pack(fill="x", padx=20, pady=12)

BTN = dict(font=(HUD, 11, "bold"), relief="flat", padx=20, pady=8,
           bd=0, cursor="hand2", fg=ICE)

connect_button = tk.Button(controls, text="CONNECT", command=connect_arduino,
                           bg="#0a6fd6", activebackground="#2aa8ff", **BTN)
connect_button.pack(side="left", padx=5)
style_button(connect_button, "#0a6fd6", "#2aa8ff")

disc_button = tk.Button(controls, text="DISCONNECT",
                        command=disconnect_arduino,
                        bg="#1b3f7a", activebackground="#2a5aa8", **BTN)
disc_button.pack(side="left", padx=5)
style_button(disc_button, "#1b3f7a", "#2a5aa8")

motion_button = tk.Button(controls, text="NEW MOTION (t = 0)",
                          command=reset_motion,
                          bg="#2a8fe0", activebackground="#5cc0ff", **BTN)
motion_button.pack(side="left", padx=5)
style_button(motion_button, "#2a8fe0", "#5cc0ff")


def toggle_hold():
    """Freeze the final results so they can be read; press again to resume."""
    global hold, held_view
    hold = not hold
    hold_button.config(text="RESUME" if hold else "HOLD RESULT")
    if not hold:
        held_view = None
    if hold:
        update_physics_panel()                     # show the final numbers now


hold_button = tk.Button(controls, text="HOLD RESULT", command=toggle_hold,
                        bg="#1a5fa8", activebackground="#2f7fd0", **BTN)
hold_button.pack(side="left", padx=5)
style_button(hold_button, "#1a5fa8", "#2f7fd0")


def toggle_auto():
    """AUTO ON: the sketch's movement time starts / stops each measurement."""
    global auto_mode
    auto_mode = not auto_mode
    auto_button.config(text="AUTO: ON" if auto_mode else "AUTO: OFF")
    reset_physics()
    hold_button.config(text="HOLD RESULT")


auto_button = tk.Button(controls, text="AUTO: ON", command=toggle_auto,
                        bg="#1a5fa8", activebackground="#2f7fd0", **BTN)
auto_button.pack(side="left", padx=5)
style_button(auto_button, "#1a5fa8", "#2f7fd0")


def toggle_sound():
    global sound_on
    sound_on = not sound_on
    sound_button.config(text="SOUND: ON" if sound_on else "SOUND: OFF")


sound_button = tk.Button(controls, text="SOUND: ON", command=toggle_sound,
                         bg="#1a5fa8", activebackground="#2f7fd0", **BTN)
sound_button.pack(side="left", padx=5)
style_button(sound_button, "#1a5fa8", "#2f7fd0")


def clear_radar():
    radar_points.clear()
    radar_age.clear()
    trail.clear()
    reset_physics()
    for r in rollers:
        r.clear()
    r_obj.set(0)
    eq1_label.config(text=EQ1_IDLE)
    eq2_label.config(text=EQ2_IDLE)
    eq3_label.config(text=EQ3_IDLE)
    info_label.config(text="")


clear_button = tk.Button(controls, text="CLEAR RADAR", command=clear_radar,
                         bg="#12356b", activebackground="#1f5199", **BTN)
clear_button.pack(side="right", padx=5)
style_button(clear_button, "#12356b", "#1f5199")


def close_app():
    disconnect_arduino()
    root.destroy()


root.protocol("WM_DELETE_WINDOW", close_app)

# =========================
# Boot-up screen
# =========================

BOOT_FRAMES = 70
boot = tk.Frame(root, bg=BG)
boot_canvas = tk.Canvas(boot, bg=BG, highlightthickness=0)
boot_canvas.pack(fill="both", expand=True)
booted = False


def finish_boot(event=None):
    global booted
    if booted:
        return
    booted = True
    boot.destroy()
    update_data()


def boot_step(n):
    if booted:
        return
    c = boot_canvas
    c.delete("all")
    w = max(c.winfo_width(), 400)
    h = max(c.winfo_height(), 400)
    cx, cy = w / 2, h / 2 - 40
    p = n / BOOT_FRAMES

    for r in (45, 80, 115):
        c.create_oval(cx - r, cy - r, cx + r, cy + r, outline=DARK_BLUE,
                      width=2)
    for i in range(14, 0, -1):
        ang = math.radians(n * 12 - i * 5)
        c.create_line(cx, cy, cx + 115 * math.cos(ang),
                      cy - 115 * math.sin(ang), width=2,
                      fill=mix(BG, BLUE, (1 - i / 14) * 0.6))
    ang = math.radians(n * 12)
    c.create_line(cx, cy, cx + 115 * math.cos(ang), cy - 115 * math.sin(ang),
                  fill=SKY, width=3)
    c.create_oval(cx - 5, cy - 5, cx + 5, cy + 5, fill=SKY, outline="")

    c.create_text(cx, cy + 165, text="SMART RADAR", fill=SKY,
                  font=(HUD, 26, "bold"))

    if p < 0.3:
        msg = "initializing ultrasonic sensor..."
    elif p < 0.6:
        msg = "calibrating servo sweep..."
    elif p < 0.9:
        msg = "loading equations of motion..."
    else:
        msg = "system ready"
    c.create_text(cx, cy + 205, text=msg, fill=BLUE, font=(HUD, 11))

    bw = 320
    c.create_rectangle(cx - bw / 2, cy + 230, cx + bw / 2, cy + 240,
                       outline=DARK_BLUE)
    c.create_rectangle(cx - bw / 2, cy + 230, cx - bw / 2 + bw * p,
                       cy + 240, fill=BLUE, outline="")
    c.create_text(cx, cy + 262, text="click to skip", fill=STEEL,
                  font=(HUD, 8))

    if n >= BOOT_FRAMES:
        finish_boot()
    else:
        root.after(40, boot_step, n + 1)


boot.place(x=0, y=0, relwidth=1, relheight=1)
boot.lift()
boot.bind("<Button-1>", finish_boot)
boot_canvas.bind("<Button-1>", finish_boot)
root.after(150, boot_step, 0)

root.mainloop()