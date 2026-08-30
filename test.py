import tkinter as tk
from tkinter import ttk, messagebox
from tkinter.scrolledtext import ScrolledText
import random
import time
from datetime import datetime
from collections import deque

# ============================================================
#  R2PB — IoT Mission Control & Dual-Power Telemetry v4.0
#  Perubahan dari v3:
#    • Hapus kompas/radar widget
#    • Mini-map menampilkan track DFRobot asli (grid T-junction)
#    • Robot bergerak otomatis di atas track menuju rak tujuan
#    • Sesampainya di rak: robot BERHENTI + log info + buku diambil otomatis
#    • Setelah buku diambil: robot otomatis balik ke BASE
#    • Sensor garis mengikuti kondisi jalur (lurus/belok)
# ============================================================

DARK_BG   = "#0b1120"
PANEL_BG  = "#111827"
CARD_BG   = "#1e2d45"
ACCENT    = "#38bdf8"
GREEN     = "#22c55e"
YELLOW    = "#eab308"
RED       = "#ef4444"
BLUE      = "#3b82f6"
MUTED     = "#64748b"
TEXT      = "#e2e8f0"
FONT_MAIN = ("Consolas", 9)
FONT_BOLD = ("Consolas", 9, "bold")


# ══════════════════════════════════════════════════════════════
#  VOLTAGE GRAPH
# ══════════════════════════════════════════════════════════════
class VoltageGraph(tk.Canvas):
    def __init__(self, parent, color=GREEN, **kw):
        super().__init__(parent, bg=PANEL_BG, bd=0, highlightthickness=0, **kw)
        self.color = color
        self.data = deque([100.0] * 60, maxlen=60)

    def push(self, val):
        self.data.append(max(0, min(100, val)))
        self._draw()

    def _draw(self):
        w = self.winfo_width() or 200
        h = self.winfo_height() or 40
        self.delete("all")
        self.create_rectangle(0, 0, w, h, fill=PANEL_BG, outline="")
        pts = list(self.data)
        step = w / max(len(pts) - 1, 1)
        coords = []
        for i, v in enumerate(pts):
            coords += [i * step, h - (v / 100) * h]
        if len(coords) >= 4:
            self.create_line(*coords, fill=self.color, width=1, smooth=True)
        cur = pts[-1]
        fg = GREEN if cur > 40 else (YELLOW if cur > 20 else RED)
        self.create_text(w - 4, 4, anchor="ne", text=f"{cur:.1f}%",
                         fill=fg, font=("Consolas", 7, "bold"))


# ══════════════════════════════════════════════════════════════
#  TRACK MAP — Rekreasi lintasan DFRobot
# ══════════════════════════════════════════════════════════════
# Koordinat node (posisi persilangan/T-junction) dalam grid piksel (cx, cy)
# Track DFRobot dianalisa: ada ~12 node utama membentuk grid 4×3
# Skala: W=360, H=260 canvas
#
# Node index:
#  0(BASE) ─ 1 ─ 2 ─ 3
#             |   |   |
#  4 ──────── 5 ─ 6 ─ 7
#             |   |   |
#  8 ──────── 9 ─10 ─11
#
# Edges (jalur antar node)

_W, _H = 420, 290
_NX = [  # x, y setiap node
    ( 70,  35), (140,  35), (250,  35), (370,  35),  # 0..3
    ( 35, 145), (140, 145), (250, 145), (370, 145),  # 4..7
    ( 35, 250), (140, 250), (250, 250), (370, 250),  # 8..11
]
_EDGES = [
    (0,1),(1,2),(2,3),          # baris atas
    (4,5),(5,6),(6,7),          # baris tengah
    (8,9),(9,10),(10,11),       # baris bawah
    (1,5),(2,6),(3,7),          # kolom kanan
    (5,9),(6,10),(7,11),        # kolom bawah kanan
    (4,8),                      # sisi kiri bawah
]
# Tiap rak = node tujuan
_RAK_NODE = {
    "Rak A-1": 1,
    "Rak A-2": 2,
    "Rak B-1": 3,
    "Rak B-2": 5,
    "Rak C-1": 6,
    "Rak C-3": 7,
    "Rak D-2": 10,
}

def _bfs_path(start, end):
    """BFS cari jalur dari start ke end di graf node."""
    from collections import deque as dq
    adj = {i: [] for i in range(len(_NX))}
    for a, b in _EDGES:
        adj[a].append(b)
        adj[b].append(a)
    q = dq([[start]])
    visited = {start}
    while q:
        path = q.popleft()
        if path[-1] == end:
            return path
        for nb in adj[path[-1]]:
            if nb not in visited:
                visited.add(nb)
                q.append(path + [nb])
    return [start, end]


class TrackMap(tk.Canvas):
    """Mini-map track DFRobot dengan animasi robot bergerak."""

    def __init__(self, parent, **kw):
        super().__init__(parent, bg="#020617", bd=0, highlightthickness=0,
                         width=_W, height=_H, **kw)
        self.robot_pos = list(_NX[0])   # [x, y] float posisi robot
        self.robot_target_node = 0
        self.path_nodes = [0]           # daftar node yang harus dilewati
        self.path_idx = 0               # indeks node berikutnya
        self.moving_forward = False
        self.moving_return  = False
        self.at_destination = False
        self._t = 0.0                   # interpolasi 0..1 antar node
        self._from_xy = list(_NX[0])
        self._to_xy   = list(_NX[0])
        self.destination_node = 0
        self.on_arrived   = None        # callback ketika tiba di tujuan
        self.on_returned  = None        # callback ketika tiba di BASE
        self._draw()

    def set_route(self, dest_node):
        """Set jalur misi: BASE(0) → dest_node."""
        self.path_nodes = _bfs_path(0, dest_node)
        self.destination_node = dest_node
        self.path_idx = 0
        self._t = 0.0
        self._from_xy = list(_NX[self.path_nodes[0]])
        self._to_xy   = list(_NX[self.path_nodes[1]] if len(self.path_nodes) > 1 else _NX[0])
        self.robot_pos = list(_NX[self.path_nodes[0]])
        self.moving_forward = True
        self.moving_return  = False
        self.at_destination = False

    def set_return(self):
        """Set jalur pulang: dest_node → BASE(0)."""
        self.path_nodes = _bfs_path(self.destination_node, 0)
        self.path_idx = 0
        self._t = 0.0
        self._from_xy = list(_NX[self.path_nodes[0]])
        self._to_xy   = list(_NX[self.path_nodes[1]] if len(self.path_nodes) > 1 else _NX[0])
        self.robot_pos = list(_NX[self.path_nodes[0]])
        self.moving_return  = True
        self.moving_forward = False
        self.at_destination = False

    def step(self, speed=0.045):
        """Maju satu langkah animasi. Dipanggil dari engine loop."""
        if not (self.moving_forward or self.moving_return):
            return
        self._t += speed
        if self._t >= 1.0:
            self._t = 0.0
            self.path_idx += 1
            if self.path_idx >= len(self.path_nodes) - 1:
                # Sampai tujuan
                node = self.path_nodes[-1]
                self.robot_pos = list(_NX[node])
                self.moving_forward = False
                self.moving_return  = False
                self.at_destination = (node == self.destination_node)
                self._draw()
                if node == self.destination_node and self.on_arrived:
                    self.on_arrived()
                elif node == 0 and self.on_returned:
                    self.on_returned()
                return
            self._from_xy = list(_NX[self.path_nodes[self.path_idx]])
            self._to_xy   = list(_NX[self.path_nodes[self.path_idx + 1]])

        fx, fy = self._from_xy
        tx, ty = self._to_xy
        self.robot_pos = [fx + (tx - fx) * self._t, fy + (ty - fy) * self._t]
        self._draw()

    def _draw(self):
        self.delete("all")
        self.create_rectangle(0, 0, _W, _H, fill="#020617", outline="")

        # ─ Gambar jalur (track) ─
        TRACK_W = 4
        TRACK_COLOR = "#1e3a5f"
        for a, b in _EDGES:
            ax, ay = _NX[a]
            bx, by = _NX[b]
            self.create_line(ax, ay, bx, by, fill=TRACK_COLOR, width=TRACK_W)

        # Garis putih tengah track (line yang diikuti sensor)
        LINE_COLOR = "#ffffff"
        for a, b in _EDGES:
            ax, ay = _NX[a]
            bx, by = _NX[b]
            self.create_line(ax, ay, bx, by, fill=LINE_COLOR, width=1, dash=(6, 4))

        # ─ Titik node ─
        for i, (nx, ny) in enumerate(_NX):
            self.create_oval(nx-4, ny-4, nx+4, ny+4, fill=CARD_BG, outline=MUTED, width=1)

        # ─ Label RAK ─
        for rak, node in _RAK_NODE.items():
            nx, ny = _NX[node]
            is_dest = (node == self.destination_node and
                       (self.moving_forward or self.moving_return or self.at_destination))
            fg = YELLOW if is_dest else "#334155"
            self.create_text(nx, ny - 14, text=rak, fill=fg,
                             font=("Consolas", 7, "bold"), anchor="s")

        # ─ BASE marker ─
        bx, by = _NX[0]
        self.create_rectangle(bx-12, by-9, bx+12, by+9, fill="#0f4", outline=GREEN, width=1)
        self.create_text(bx, by, text="BASE", fill=DARK_BG, font=("Consolas", 7, "bold"))

        # ─ Jalur misi (highlight) ─
        if len(self.path_nodes) > 1:
            for i in range(len(self.path_nodes) - 1):
                ax, ay = _NX[self.path_nodes[i]]
                bx2, by2 = _NX[self.path_nodes[i + 1]]
                color = ACCENT if self.moving_forward else BLUE
                self.create_line(ax, ay, bx2, by2, fill=color, width=2)

        # ─ Robot marker ─
        rx, ry = self.robot_pos
        self.create_oval(rx-7, ry-7, rx+7, ry+7, fill=YELLOW, outline="white", width=1)
        self.create_text(rx, ry, text="R", fill=DARK_BG, font=("Consolas", 7, "bold"))

        # ─ Tujuan marker ─
        if self.destination_node and not (self.at_destination and not self.moving_return):
            dx, dy = _NX[self.destination_node]
            self.create_rectangle(dx-9, dy-9, dx+9, dy+9,
                                  outline=YELLOW, width=2, dash=(3, 2))


# ══════════════════════════════════════════════════════════════
#  DASHBOARD UTAMA
# ══════════════════════════════════════════════════════════════
class R2PBDashboard:
    def __init__(self, root):
        self.root = root
        self.root.title("R2PB MONITORING SYSTEM")
        self.root.geometry("1360x860")
        self.root.configure(bg=DARK_BG)
        self.root.minsize(1280, 800)

        # ── STATE ──────────────────────────────────────────────
        self.bat_esp   = 98.0
        self.bat_motor = 95.0
        self.is_moving       = False
        self.waiting_pickup  = False   # robot berhenti di rak, tunggu ambil buku
        self.robot_status    = "ONLINE (STANDBY)"
        self.mission_start_time = None
        self.total_missions  = 0
        self.total_distance  = 0
        self.led_state       = False
        self.warning_shown   = {"esp_20": False, "mot_20": False,
                                "esp_10": False, "mot_10": False}

        self.buku_terpilih = {"judul": "-", "rak": "-", "jarak_cm": 0}
        self.database = {
            "mewarnai":    {"judul": "Logika Fuzzy & Kecerdasan Buatan",     "rak": "Rak A-2", "lantai": 1, "jarak_cm": 320},
            "star wars":   {"judul": "Panduan Robotika Dasar ala R2-D2",     "rak": "Rak B-1", "lantai": 1, "jarak_cm": 210},
            "mekanika":    {"judul": "Analisis Statika Struktur & Tegangan", "rak": "Rak C-3", "lantai": 2, "jarak_cm": 540},
            "arduino":     {"judul": "ESP32 & Arduino: Proyek IoT Terapan",  "rak": "Rak A-1", "lantai": 1, "jarak_cm": 180},
            "python":      {"judul": "Python untuk Embedded Systems",        "rak": "Rak D-2", "lantai": 2, "jarak_cm": 620},
            "jaringan":    {"judul": "Jaringan Komputer & Protokol TCP/IP",  "rak": "Rak C-1", "lantai": 3, "jarak_cm": 890},
            "elektronika": {"judul": "Elektronika Daya & Motor Control",     "rak": "Rak B-2", "lantai": 1, "jarak_cm": 410},
        }

        self._build_ui()
        self.root.after(300, self._engine_loop)
        self.root.after(800, self._led_blink_loop)
        self.root.after(100, self._stopwatch_loop)

    # ══════════════════════════════════════════════════════════
    #  UI
    # ══════════════════════════════════════════════════════════
    def _build_ui(self):
        self._build_header()
        body = tk.Frame(self.root, bg=DARK_BG)
        body.pack(fill="both", expand=True, padx=14, pady=10)

        left = tk.Frame(body, bg=DARK_BG, width=340)
        left.pack(side="left", fill="both", padx=(0, 6))
        left.pack_propagate(False)

        mid = tk.Frame(body, bg=DARK_BG, width=420)
        mid.pack(side="left", fill="both", padx=6)
        mid.pack_propagate(False)

        right = tk.Frame(body, bg=DARK_BG)
        right.pack(side="right", fill="both", expand=True, padx=(6, 0))

        self._build_left(left)
        self._build_mid(mid)
        self._build_right(right)
        self._build_footer()

    def _build_header(self):
        hdr = tk.Frame(self.root, bg="#0d1b2e", height=60)
        hdr.pack(fill="x")
        hdr.pack_propagate(False)

        self.led_canvas = tk.Canvas(hdr, width=16, height=16, bg="#0d1b2e",
                                    bd=0, highlightthickness=0)
        self.led_canvas.pack(side="left", padx=(20, 8), pady=22)
        self._draw_led(GREEN)

        tk.Label(hdr, text="R2PB MONITORING SYSTEM",
                 font=("Consolas", 14, "bold"), fg=ACCENT, bg="#0d1b2e").pack(side="left")

        right = tk.Frame(hdr, bg="#0d1b2e")
        right.pack(side="right", padx=20)
        self.lbl_clock = tk.Label(right, text="", font=FONT_BOLD, fg=MUTED, bg="#0d1b2e")
        self.lbl_clock.pack(side="right", padx=14)
        tk.Label(right, text="📶  ESP32 AP  192.168.4.1",
                 font=FONT_BOLD, fg=GREEN, bg="#0d1b2e").pack(side="right", padx=14)
        self._tick_clock()

    # ── LEFT ──────────────────────────────────────────────────
    def _build_left(self, p):
        grp = self._card(p, "⚡  DUAL-POWER MONITOR")
        grp.pack(fill="x", pady=(0, 8))

        # ── ESP32 battery ──
        tk.Label(grp, text="🔋 ESP32 Core  (7.4V  2S Li-Ion)",
                 font=("Consolas", 8), fg=TEXT, bg=PANEL_BG
                 ).pack(anchor="w", padx=12, pady=(8, 2))
        row_esp = tk.Frame(grp, bg=PANEL_BG)
        row_esp.pack(fill="x", padx=12, pady=(0, 2))
        sn1 = "E1.Horizontal.TProgressbar"
        s = ttk.Style(); s.theme_use("default")
        s.configure(sn1, troughcolor=CARD_BG, background=GREEN, thickness=10)
        self.prog_esp = ttk.Progressbar(row_esp, orient="horizontal",
                                        mode="determinate", style=sn1)
        self.prog_esp.pack(side="left", fill="x", expand=True)
        self.lbl_esp = tk.Label(row_esp, text="98.0%  (7.4V)", font=FONT_BOLD,
                                fg=GREEN, bg=PANEL_BG, width=16, anchor="e")
        self.lbl_esp.pack(side="right", padx=(6, 0))
        self.vg_esp = VoltageGraph(grp, color=GREEN, height=34)
        self.vg_esp.pack(fill="x", padx=12, pady=(0, 6))

        # ── Motor battery ──
        tk.Label(grp, text="🔋 Worm Motor  (14.8V  4S Li-Ion)",
                 font=("Consolas", 8), fg=TEXT, bg=PANEL_BG
                 ).pack(anchor="w", padx=12, pady=(4, 2))
        row_mot = tk.Frame(grp, bg=PANEL_BG)
        row_mot.pack(fill="x", padx=12, pady=(0, 2))
        sn2 = "E2.Horizontal.TProgressbar"
        s.configure(sn2, troughcolor=CARD_BG, background=ACCENT, thickness=10)
        self.prog_mot = ttk.Progressbar(row_mot, orient="horizontal",
                                        mode="determinate", style=sn2)
        self.prog_mot.pack(side="left", fill="x", expand=True)
        self.lbl_mot = tk.Label(row_mot, text="95.0%  (14.8V)", font=FONT_BOLD,
                                fg=ACCENT, bg=PANEL_BG, width=16, anchor="e")
        self.lbl_mot.pack(side="right", padx=(6, 0))
        self.vg_mot = VoltageGraph(grp, color=ACCENT, height=34)
        self.vg_mot.pack(fill="x", padx=12, pady=(0, 6))

        # ── Switch status ──
        sw = tk.Frame(grp, bg=PANEL_BG)
        sw.pack(fill="x", padx=12, pady=(0, 10))
        self.lbl_sw_esp = tk.Label(sw, text="SWITCH ESP32  ●  ON",
                                   font=("Consolas", 8, "bold"), fg=GREEN, bg=CARD_BG, padx=6, pady=4)
        self.lbl_sw_esp.pack(side="left", fill="x", expand=True, padx=(0, 3))
        self.lbl_sw_mot = tk.Label(sw, text="DETENT MOTOR  ●  ON",
                                   font=("Consolas", 8, "bold"), fg=ACCENT, bg=CARD_BG, padx=6, pady=4)
        self.lbl_sw_mot.pack(side="right", fill="x", expand=True, padx=(3, 0))

        # Web search
        grp2 = self._card(p, "🌐  WEB SEARCH & MISSION DISPATCH")
        grp2.pack(fill="both", expand=True)

        tk.Label(grp2, text="Ketik judul buku:", font=FONT_MAIN, fg=MUTED, bg=PANEL_BG
                 ).pack(anchor="w", padx=12, pady=(8, 2))

        sf = tk.Frame(grp2, bg=PANEL_BG)
        sf.pack(fill="x", padx=12, pady=(0, 4))
        self.ent_search = tk.Entry(sf, font=("Consolas", 10), bg=CARD_BG, fg=TEXT,
                                   insertbackground=TEXT, bd=0)
        self.ent_search.pack(side="left", fill="x", expand=True, ipady=5, padx=(0, 4))
        self.ent_search.bind("<Return>", lambda e: self._cari())
        tk.Button(sf, text="CARI", font=FONT_BOLD, bg=BLUE, fg="white",
                  bd=0, padx=8, command=self._cari).pack(side="right")

        tk.Label(grp2, text="Kata kunci: " + ", ".join(self.database.keys()),
                 font=("Consolas", 7), fg=MUTED, bg=PANEL_BG,
                 wraplength=300, justify="left").pack(anchor="w", padx=12, pady=(0, 6))

        mf = tk.Frame(grp2, bg=CARD_BG)
        mf.pack(fill="x", padx=12, pady=(0, 8))
        self.lbl_ws = tk.Label(mf, text="Status Web: Menunggu pencarian…",
                               font=("Consolas", 8, "italic"), fg=MUTED, bg=CARD_BG,
                               wraplength=300, justify="left")
        self.lbl_ws.pack(anchor="w", padx=8, pady=(6, 2))
        self.lbl_wj = tk.Label(mf, text="Judul  : —", font=FONT_BOLD, fg=TEXT, bg=CARD_BG,
                               anchor="w", wraplength=300, justify="left")
        self.lbl_wj.pack(fill="x", padx=8)
        self.lbl_wr = tk.Label(mf, text="Target : —", font=FONT_BOLD, fg=TEXT, bg=CARD_BG,
                               anchor="w", wraplength=300, justify="left")
        self.lbl_wr.pack(fill="x", padx=8, pady=(0, 6))

        bf = tk.Frame(grp2, bg=PANEL_BG)
        bf.pack(fill="x", padx=12, pady=(0, 6))
        self.btn_start = self._btn(bf, "▶  START MISSION", "#16a34a", self._start, False)
        self.btn_start.pack(fill="x", pady=2)

        # Tombol konfirmasi buku ditemukan
        self.btn_konfirmasi = self._btn(
            bf,
            "📦  KONFIRMASI BUKU DITEMUKAN",
            "#dc2626",
            self._buku_diambil,
            False
        )
        self.btn_konfirmasi.pack(fill="x", pady=2)

        # Label hint di bawah tombol
        self.lbl_konfirmasi_hint = tk.Label(
            grp2,
            text="⬆  Tekan setelah buku diambil dari rak",
            font=("Consolas", 8, "italic"),
            fg=MUTED, bg=PANEL_BG, justify="left",
            wraplength=300
        )
        self.lbl_konfirmasi_hint.pack(anchor="w", padx=12, pady=(0, 6))

        # Info alur
        info = tk.Label(grp2,
            text="ℹ  Robot berhenti otomatis saat tiba di rak.\n   Tekan konfirmasi → robot kembali ke BASE.",
            font=("Consolas", 8), fg=MUTED, bg=PANEL_BG, justify="left",
            wraplength=300)
        info.pack(anchor="w", padx=12, pady=(0, 10))

    # ── MID ───────────────────────────────────────────────────
    def _build_mid(self, p):
        grp1 = self._card(p, "🤖  STATUS OPERASIONAL ROBOT")
        grp1.pack(fill="x", pady=(0, 8))
        self.lbl_status = tk.Label(grp1, text=self.robot_status,
                                   font=("Consolas", 12, "bold"), fg=GREEN,
                                   bg=CARD_BG, height=2, wraplength=400, justify="center")
        self.lbl_status.pack(fill="x", padx=12, pady=8)
        sf2 = tk.Frame(grp1, bg=PANEL_BG)
        sf2.pack(fill="x", padx=12, pady=(0, 8))
        self.lbl_timer = tk.Label(sf2, text="⏱  00:00", font=FONT_BOLD, fg=MUTED, bg=PANEL_BG)
        self.lbl_timer.pack(side="left")
        self.lbl_stats = tk.Label(sf2, text="Misi: 0 | Jarak: 0 cm", font=FONT_MAIN, fg=MUTED, bg=PANEL_BG)
        self.lbl_stats.pack(side="right")

        grp2 = self._card(p, "🔩  LIVE WORM GEAR MOTOR TELEMETRY (PWM)")
        grp2.pack(fill="x", pady=(0, 8))
        self.prog_ml, self.lbl_ml = self._motor_row(grp2, "KIRI", 0)
        self.prog_mr, self.lbl_mr = self._motor_row(grp2, "KANAN", 1)

        grp3 = self._card(p, "🔍  SENSOR GARIS BFD-1000 (5-CH LINE TRACKER)")
        grp3.pack(fill="x", pady=(0, 8))
        sc = tk.Frame(grp3, bg=PANEL_BG)
        sc.pack(pady=12, padx=10, fill="x")
        self.sensor_leds = []
        names = ["CH1 Kiri-L", "CH2 Kiri-D", "CH3 Tengah", "CH4 Kanan-D", "CH5 Kanan-L"]
        for i, n in enumerate(names):
            col = tk.Frame(sc, bg=PANEL_BG)
            col.grid(row=0, column=i, padx=6)
            lbl = tk.Label(col, text="0", font=("Consolas", 12, "bold"),
                           fg=MUTED, bg=CARD_BG, width=6, height=2)
            lbl.pack()
            tk.Label(col, text=n, font=("Consolas", 7), fg=MUTED, bg=PANEL_BG,
                     wraplength=70, justify="center").pack(pady=(3, 0))
            self.sensor_leds.append(lbl)

        # ── API MESSAGE MONITOR ────────────────────────────────
        grp4 = self._card(p, "🌐  API MESSAGE MONITOR — WEB ↔ ESP32")
        grp4.pack(fill="both", expand=True, pady=(0, 0))

        # Header baris counter
        hdr_api = tk.Frame(grp4, bg=PANEL_BG)
        hdr_api.pack(fill="x", padx=12, pady=(8, 4))
        self.lbl_api_rx_cnt = tk.Label(hdr_api, text="RX: 0 msg",
                                       font=FONT_BOLD, fg=GREEN, bg=PANEL_BG)
        self.lbl_api_rx_cnt.pack(side="left")
        self.lbl_api_tx_cnt = tk.Label(hdr_api, text="TX: 0 msg",
                                       font=FONT_BOLD, fg=ACCENT, bg=PANEL_BG)
        self.lbl_api_tx_cnt.pack(side="right")

        # Kolom RX / TX berdampingan
        cols = tk.Frame(grp4, bg=PANEL_BG)
        cols.pack(fill="both", expand=True, padx=12, pady=(0, 10))
        cols.columnconfigure(0, weight=1)
        cols.columnconfigure(1, weight=1)

        # ── RX (diterima dari website) ──
        tk.Label(cols, text="◀ DITERIMA (Website → ESP32)",
                 font=("Consolas", 8, "bold"), fg=GREEN, bg=PANEL_BG
                 ).grid(row=0, column=0, sticky="w", padx=(0, 4), pady=(0, 3))
        rx_frame = tk.Frame(cols, bg="#020617", bd=1, relief="sunken")
        rx_frame.grid(row=1, column=0, sticky="nsew", padx=(0, 4))
        cols.rowconfigure(1, weight=1)
        self.txt_rx = ScrolledText(rx_frame, height=6, bg="#020617", fg=GREEN,
                                   font=("Consolas", 8), bd=0,
                                   selectbackground=CARD_BG, state="disabled")
        self.txt_rx.pack(fill="both", expand=True)
        self.txt_rx.tag_config("ts", foreground=MUTED)
        self.txt_rx.tag_config("body", foreground=GREEN)
        self.txt_rx.tag_config("err", foreground=RED)

        # ── TX (dikirim ke website) ──
        tk.Label(cols, text="▶ DIKIRIM  (ESP32 → Website)",
                 font=("Consolas", 8, "bold"), fg=ACCENT, bg=PANEL_BG
                 ).grid(row=0, column=1, sticky="w", padx=(4, 0), pady=(0, 3))
        tx_frame = tk.Frame(cols, bg="#020617", bd=1, relief="sunken")
        tx_frame.grid(row=1, column=1, sticky="nsew", padx=(4, 0))
        self.txt_tx = ScrolledText(tx_frame, height=6, bg="#020617", fg=ACCENT,
                                   font=("Consolas", 8), bd=0,
                                   selectbackground=CARD_BG, state="disabled")
        self.txt_tx.pack(fill="both", expand=True)
        self.txt_tx.tag_config("ts", foreground=MUTED)
        self.txt_tx.tag_config("body", foreground=ACCENT)
        self.txt_tx.tag_config("ok", foreground="#34d399")

        # Inisialisasi counter
        self._api_rx_count = 0
        self._api_tx_count = 0

        # Seed pesan awal
        self._api_rx("GET /search  (init)", "ok")
        self._api_tx("200 OK  server ready", "ok")



    # ── RIGHT ─────────────────────────────────────────────────
    def _build_right(self, p):
        grp_map = self._card(p, "🗺  TRACK MAP — LINTASAN DFRobot (LIVE)")
        grp_map.pack(fill="x", pady=(0, 8))

        self.track_map = TrackMap(grp_map)
        self.track_map.pack(padx=12, pady=(10, 4))
        self.track_map.on_arrived  = self._robot_arrived
        self.track_map.on_returned = self._robot_returned

        # Legenda
        leg = tk.Frame(grp_map, bg=PANEL_BG)
        leg.pack(fill="x", padx=12, pady=(0, 10))
        for color, text in [(ACCENT, "Rute Misi"), (BLUE, "Rute Pulang"),
                            (YELLOW, "Robot"), (GREEN, "BASE")]:
            tk.Label(leg, text=f"■ {text}", font=("Consolas", 8), fg=color, bg=PANEL_BG
                     ).pack(side="left", padx=10)

        grp_log = self._card(p, "📡  ESP32 WEB SERVER — LIVE TERMINAL LOG")
        grp_log.pack(fill="both", expand=True)
        self.txt_log = ScrolledText(grp_log, height=10, bg="#020617", fg="#34d399",
                                    font=("Consolas", 9), bd=0, selectbackground=CARD_BG)
        self.txt_log.pack(fill="both", expand=True, padx=12, pady=(6, 12))
        self.txt_log.tag_config("warn", foreground=YELLOW)
        self.txt_log.tag_config("err",  foreground=RED)
        self.txt_log.tag_config("ok",   foreground=GREEN)
        self.txt_log.tag_config("info", foreground=ACCENT)

        self._log("ESP32 Web Server diinisialisasi pada IP: 192.168.4.1", "info")
        self._log("Dual-power subsystem online — ESP 7.4V | Motor 14.8V", "ok")
        self._log("Line follower BFD-1000 (5-ch) dikalibrasi. Siap misi.", "ok")
        self._log("Menunggu pencarian buku dari client website…")

    def _build_footer(self):
        ft = tk.Frame(self.root, bg="#0d1b2e", height=40)
        ft.pack(fill="x", side="bottom")
        ft.pack_propagate(False)
        for text, cmd in [("RESET SEMUA", self._reset_all),
                           ("STATISTIK",   self._show_stats),
                           ("TENTANG",     self._show_about)]:
            tk.Button(ft, text=text, font=("Consolas", 9, "bold"),
                      bg=CARD_BG, fg=MUTED, bd=0, padx=12,
                      command=cmd).pack(side="left", padx=(14, 2), pady=8)
        tk.Label(ft, text="R2PB © 2025 — Sistem Perpustakaan Otomatis Berbasis ESP32 IoT",
                 font=("Consolas", 8), fg=MUTED, bg="#0d1b2e").pack(side="right", padx=18)

    # ══════════════════════════════════════════════════════════
    #  WIDGET HELPERS
    # ══════════════════════════════════════════════════════════
    def _card(self, parent, title):
        return tk.LabelFrame(parent, text=f" {title} ",
                             font=("Consolas", 9, "bold"), fg=MUTED,
                             bg=PANEL_BG, bd=1, relief="groove")

    def _btn(self, parent, text, color, cmd, enabled=True):
        return tk.Button(parent, text=text, font=FONT_BOLD, bg=color, fg="white",
                         activebackground=color, bd=0, pady=5,
                         state="normal" if enabled else "disabled",
                         command=cmd, disabledforeground="#475569")

    def _motor_row(self, parent, label, row):
        sn = f"M{row}.Horizontal.TProgressbar"
        s = ttk.Style(); s.theme_use("default")
        s.configure(sn, troughcolor=CARD_BG, background=ACCENT, thickness=12)
        fr = tk.Frame(parent, bg=PANEL_BG)
        fr.pack(fill="x", padx=12, pady=4)
        tk.Label(fr, text=f"MOTOR {label}:", font=FONT_BOLD,
                 fg=TEXT, bg=PANEL_BG, width=13, anchor="w").pack(side="left")
        pb = ttk.Progressbar(fr, orient="horizontal", mode="determinate",
                             style=sn, length=160)
        pb.pack(side="left", padx=(6, 6))
        lbl = tk.Label(fr, text="  0 PWM", font=FONT_BOLD,
                       fg=MUTED, bg=PANEL_BG, width=8, anchor="w")
        lbl.pack(side="left")
        return pb, lbl

    def _draw_led(self, color):
        self.led_canvas.delete("all")
        self.led_canvas.create_oval(1, 1, 15, 15, fill=color, outline="")

    # ══════════════════════════════════════════════════════════
    #  LOGGING + CLOCK
    # ══════════════════════════════════════════════════════════
    def _log(self, msg, tag=""):
        ts = datetime.now().strftime("%H:%M:%S")
        self.txt_log.insert(tk.END, f"[{ts}] {msg}\n", tag or "")
        self.txt_log.see(tk.END)

    def _api_rx(self, msg, tag="body"):
        """Tulis pesan masuk (website → ESP32) ke panel RX."""
        self._api_rx_count += 1
        self.lbl_api_rx_cnt.config(text=f"RX: {self._api_rx_count} msg")
        ts = datetime.now().strftime("%H:%M:%S")
        self.txt_rx.config(state="normal")
        self.txt_rx.insert(tk.END, f"[{ts}] ", "ts")
        self.txt_rx.insert(tk.END, f"{msg}\n", tag)
        self.txt_rx.see(tk.END)
        self.txt_rx.config(state="disabled")

    def _api_tx(self, msg, tag="body"):
        """Tulis pesan keluar (ESP32 → website) ke panel TX."""
        self._api_tx_count += 1
        self.lbl_api_tx_cnt.config(text=f"TX: {self._api_tx_count} msg")
        ts = datetime.now().strftime("%H:%M:%S")
        self.txt_tx.config(state="normal")
        self.txt_tx.insert(tk.END, f"[{ts}] ", "ts")
        self.txt_tx.insert(tk.END, f"{msg}\n", tag)
        self.txt_tx.see(tk.END)
        self.txt_tx.config(state="disabled")

    def _tick_clock(self):
        self.lbl_clock.config(text=datetime.now().strftime("%d/%m/%Y  %H:%M:%S"))
        self.root.after(1000, self._tick_clock)

    # ══════════════════════════════════════════════════════════
    #  LED + STOPWATCH
    # ══════════════════════════════════════════════════════════
    def _led_blink_loop(self):
        self.led_state = not self.led_state
        if self.waiting_pickup:
            self._draw_led(YELLOW if self.led_state else DARK_BG)
        elif self.is_moving:
            self._draw_led(ACCENT if self.led_state else DARK_BG)
        else:
            self._draw_led(GREEN)
        self.root.after(600, self._led_blink_loop)

    def _stopwatch_loop(self):
        if (self.is_moving or self.waiting_pickup) and self.mission_start_time:
            el = int(time.time() - self.mission_start_time)
            m, s = divmod(el, 60)
            self.lbl_timer.config(text=f"⏱  {m:02d}:{s:02d}", fg=YELLOW)
        else:
            self.lbl_timer.config(fg=MUTED)
        self.root.after(500, self._stopwatch_loop)

    # ══════════════════════════════════════════════════════════
    #  WEB SEARCH
    # ══════════════════════════════════════════════════════════
    def _cari(self):
        q = self.ent_search.get().strip().lower()
        if q in self.database:
            self.buku_terpilih = self.database[q]
            self.lbl_ws.config(text="✔ DATA SINKRON — Sinyal Wi-Fi Terkirim ke ESP32", fg=GREEN)
            self.lbl_wj.config(text=f"Judul  : {self.buku_terpilih['judul']}")
            rak = self.buku_terpilih['rak']
            self.lbl_wr.config(text=f"Target : {rak}  (Lt.{self.buku_terpilih['lantai']})")
            self.btn_start.config(state="normal")
            self._log(f"HTTP GET /search?q='{q}' → 200 OK", "ok")
            self._log(f"ESP32 terima target: {rak} | Est. jarak: {self.buku_terpilih['jarak_cm']} cm", "info")
            self._api_rx(f"GET /search?q={q}", "body")
            self._api_tx(f"200 OK  target={rak}", "ok")
        else:
            messagebox.showwarning("404 Not Found",
                f"Buku '{q}' tidak ditemukan.\nCoba: {', '.join(self.database.keys())}")
            self._log(f"HTTP GET /search?q='{q}' → 404 NOT FOUND", "err")
            self._api_rx(f"GET /search?q={q}", "body")
            self._api_tx(f"404 NOT FOUND", "err")

    # ══════════════════════════════════════════════════════════
    #  MISSION FLOW
    # ══════════════════════════════════════════════════════════
    def _set_status(self, text, color):
        self.robot_status = text
        self.lbl_status.config(text=text, fg=color)

    def _start(self):
        rak = self.buku_terpilih["rak"]
        dest_node = _RAK_NODE.get(rak, 1)

        self._set_status(f"BERGERAK → {rak}", YELLOW)
        self.is_moving = True
        self.waiting_pickup = False
        self.mission_start_time = time.time()
        self.btn_start.config(state="disabled")

        self.track_map.set_route(dest_node)
        self._log("Misi diaktifkan — 14.8V ke Worm Gear Motor Driver", "ok")
        self._log(f"Line follower aktif. Robot menuju {rak}…", "info")
        self._log(f"ESP32 PWM OUTPUT: L=190 R=190 (MAJU LURUS)")
        self._api_rx(f"POST /mission/start  rak={rak}", "body")
        self._api_tx(f"202 Accepted  robot=moving", "ok")

    def _robot_arrived(self):
        """Dipanggil oleh TrackMap saat robot sampai di rak."""
        rak = self.buku_terpilih["rak"]
        self.is_moving = False
        self.waiting_pickup = True

        self._set_status(f"TIBA DI {rak} — MENUNGGU USER AMBIL BUKU", YELLOW)
        self._log("─" * 50, "info")
        self._log(f"✅ ROBOT SAMPAI DI {rak}!", "ok")
        self._log(f"Buku: \"{self.buku_terpilih['judul']}\"", "ok")
        self._log("Motor BERHENTI — PWM L=0 R=0", "warn")
        self._log("Sensor: semua channel OFF (diam di simpang)", "info")
        self._log("Menunggu konfirmasi user via web: buku diambil…", "info")
        self._log("─" * 50, "info")

        # Motor berhenti
        self.prog_ml['value'] = 0
        self.prog_mr['value'] = 0
        self.lbl_ml.config(text="0 PWM", fg=MUTED)
        self.lbl_mr.config(text="0 PWM", fg=MUTED)

        # Aktifkan tombol konfirmasi — user harus tekan manual
        self.btn_konfirmasi.config(state="normal", bg="#dc2626")
        self.lbl_konfirmasi_hint.config(fg=YELLOW, text="⬆  Tekan setelah buku diambil dari rak!")
        self._api_tx(f"200 OK  robot=arrived  rak={rak}", "ok")
        self._api_rx(f"GET /status  (polling website)", "body")

    def _buku_diambil(self):
        if not self.waiting_pickup:
            return
        self.btn_konfirmasi.config(state="disabled", bg=MUTED)
        self.lbl_konfirmasi_hint.config(fg=MUTED, text="⬆  Tekan setelah buku diambil dari rak")
        self._log("📦 Buku DIAMBIL oleh user (konfirmasi via website).", "ok")
        self._log("HTTP POST /confirm-pickup → 200 OK", "ok")
        self._set_status("BUKU DIAMBIL — MEMULAI PERJALANAN KEMBALI", ACCENT)
        self.waiting_pickup = False
        self._api_rx("POST /confirm-pickup", "body")
        self._api_tx("200 OK  robot=returning", "ok")

        # Langsung mulai kembali
        self.root.after(1500, self._pulang)

    def _pulang(self):
        self.is_moving = True
        self._set_status("KEMBALI KE BASE — Line Follower Mundur", BLUE)
        self.track_map.set_return()
        self._log("Polaritas PWM dibalik — robot bergerak kembali ke BASE", "info")
        self._log("ESP32 PWM OUTPUT: L=190 R=190 (BALIK ARAH)", "info")

    def _robot_returned(self):
        """Dipanggil oleh TrackMap saat robot kembali ke BASE."""
        elapsed = int(time.time() - self.mission_start_time) if self.mission_start_time else 0
        self.total_missions += 1
        self.total_distance += self.buku_terpilih.get("jarak_cm", 0) * 2
        self.is_moving = False
        self.waiting_pickup = False
        self.mission_start_time = None

        self._set_status("ONLINE — STANDBY  (Siap Misi Berikutnya)", GREEN)
        self.lbl_ws.config(text="Status Web: Menunggu pencarian…", fg=MUTED)
        self.lbl_wj.config(text="Judul  : —")
        self.lbl_wr.config(text="Target : —")
        self.ent_search.delete(0, tk.END)
        self.lbl_stats.config(text=f"Misi: {self.total_missions} | Jarak: {self.total_distance} cm")
        self.btn_start.config(state="disabled")
        self.btn_konfirmasi.config(state="disabled", bg=MUTED)
        self.lbl_konfirmasi_hint.config(fg=MUTED, text="⬆  Tekan setelah buku diambil dari rak")

        self._log("─" * 50, "ok")
        self._log(f"🏁 Robot parkir aman di BASE.", "ok")
        self._log(f"Misi #{self.total_missions} selesai | Durasi: {elapsed}s | Jarak: {self.buku_terpilih['jarak_cm']*2} cm", "ok")
        self._log("Motor OFF — Detent switch aktif. Siap misi berikutnya.", "info")
        self._log("─" * 50, "ok")
        self._api_tx(f"200 OK  mission=complete  #misi={self.total_missions}", "ok")
        self._api_rx("GET /status  standby", "body")

    # ══════════════════════════════════════════════════════════
    #  ENGINE LOOP
    # ══════════════════════════════════════════════════════════
    def _engine_loop(self):
        # Battery
        if self.is_moving:
            self.bat_motor = max(0, self.bat_motor - 0.10)
            self.bat_esp   = max(0, self.bat_esp   - 0.015)
        else:
            self.bat_esp = max(0, self.bat_esp - 0.003)

        self._update_battery_ui()
        self._battery_warnings()

        if self.is_moving:
            self._sim_moving()
        elif not self.is_moving and not self.waiting_pickup:
            self._sim_standby()

        # Animasi track map
        if self.is_moving:
            self.track_map.step(speed=0.06)

        self.root.after(350, self._engine_loop)

    def _update_battery_ui(self):
        self.prog_esp['value'] = self.bat_esp
        self.prog_mot['value'] = self.bat_motor
        ce = GREEN if self.bat_esp > 40 else (YELLOW if self.bat_esp > 20 else RED)
        cm = ACCENT if self.bat_motor > 40 else (YELLOW if self.bat_motor > 20 else RED)
        self.lbl_esp.config(text=f"{self.bat_esp:.1f}%  (7.4V)", fg=ce)
        self.lbl_mot.config(text=f"{self.bat_motor:.1f}%  (14.8V)", fg=cm)
        self.vg_esp.push(self.bat_esp)
        self.vg_mot.push(self.bat_motor)
        self.lbl_sw_esp.config(fg=GREEN if self.bat_esp > 10 else RED)
        self.lbl_sw_mot.config(fg=ACCENT if self.bat_motor > 10 else RED)

    def _battery_warnings(self):
        for key, val, thr, msg, tag in [
            ("esp_20", self.bat_esp,   20, "⚠ BATERAI ESP32 di bawah 20%!", "warn"),
            ("esp_10", self.bat_esp,   10, "🔴 KRITIS: Baterai ESP32 < 10%!", "err"),
            ("mot_20", self.bat_motor, 20, "⚠ BATERAI MOTOR di bawah 20%!", "warn"),
            ("mot_10", self.bat_motor, 10, "🔴 KRITIS: Baterai Motor < 10%!", "err"),
        ]:
            if val < thr and not self.warning_shown[key]:
                self.warning_shown[key] = True
                self._log(msg, tag)

    def _sim_moving(self):
        # Tentukan jenis jalur berdasarkan arah gerak robot di track
        from_n = self.track_map.path_nodes[self.track_map.path_idx] if self.track_map.path_nodes else 0
        to_n   = self.track_map.path_nodes[min(self.track_map.path_idx+1, len(self.track_map.path_nodes)-1)]
        fx, fy = _NX[from_n]
        tx, ty = _NX[to_n]

        # Deteksi arah: horizontal = belok kalau sensor 3 aktif, vertikal sama
        dx, dy = tx - fx, ty - fy
        t = self.track_map._t

        # Sensor: lurus tengah saat t 0.3-0.7, agak miring saat awal/akhir segmen
        if 0.25 < t < 0.75:
            line = [0, 0, 1, 0, 0]
            pl, pr = 190, 190
        elif t <= 0.25:
            # Memutar dari simpang sebelumnya
            line = [0, 1, 1, 0, 0] if random.random() > 0.5 else [0, 0, 1, 1, 0]
            pl, pr = (120, 190) if line[1] else (190, 120)
        else:
            # Mendekati simpang berikutnya
            line = [0, 0, 1, 0, 0]
            pl, pr = 175, 175

        self.prog_ml['value'] = (pl / 255) * 100
        self.prog_mr['value'] = (pr / 255) * 100
        self.lbl_ml.config(text=f"{pl} PWM", fg=YELLOW)
        self.lbl_mr.config(text=f"{pr} PWM", fg=YELLOW)
        for i, v in enumerate(line):
            self.sensor_leds[i].config(bg="#ffffff" if v else CARD_BG,
                                       fg=DARK_BG if v else MUTED, text=str(v))

    def _sim_standby(self):
        self.prog_ml['value'] = 0
        self.prog_mr['value'] = 0
        self.lbl_ml.config(text="0 PWM", fg=MUTED)
        self.lbl_mr.config(text="0 PWM", fg=MUTED)
        for lbl in self.sensor_leds:
            lbl.config(bg=CARD_BG, fg=MUTED, text="0")

    # ══════════════════════════════════════════════════════════
    #  DIALOGS
    # ══════════════════════════════════════════════════════════
    def _reset_all(self):
        if messagebox.askyesno("Reset", "Reset semua data termasuk baterai dan statistik?"):
            self.bat_esp = 100.0; self.bat_motor = 100.0
            self.total_missions = 0; self.total_distance = 0
            self.is_moving = False; self.waiting_pickup = False
            self.warning_shown = {k: False for k in self.warning_shown}
            self._set_status("ONLINE (STANDBY)", GREEN)
            self.btn_start.config(state="disabled")
            self.btn_konfirmasi.config(state="disabled", bg=MUTED)
            self.lbl_konfirmasi_hint.config(fg=MUTED, text="⬆  Tekan setelah buku diambil dari rak")
            self.lbl_stats.config(text="Misi: 0 | Jarak: 0 cm")
            self.track_map.robot_pos = list(_NX[0])
            self.track_map.path_nodes = [0]
            self.track_map.moving_forward = False
            self.track_map.moving_return  = False
            self.track_map._draw()
            self._log("SISTEM DIRESET — semua nilai kembali ke default.", "warn")
            self._api_rx_count = 0
            self._api_tx_count = 0
            self.lbl_api_rx_cnt.config(text="RX: 0 msg")
            self.lbl_api_tx_cnt.config(text="TX: 0 msg")
            self.txt_rx.config(state="normal"); self.txt_rx.delete("1.0", tk.END); self.txt_rx.config(state="disabled")
            self.txt_tx.config(state="normal"); self.txt_tx.delete("1.0", tk.END); self.txt_tx.config(state="disabled")
            self._api_rx("GET /reset  (sistem direset)", "ok")
            self._api_tx("200 OK  standby", "ok")

    def _show_stats(self):
        w = tk.Toplevel(self.root)
        w.title("Statistik Misi"); w.configure(bg=DARK_BG); w.geometry("340x240")
        tk.Label(w, text="📊  STATISTIK MISI R2PB", font=("Consolas", 11, "bold"),
                 fg=ACCENT, bg=DARK_BG).pack(pady=16)
        for k, v in [
            ("Total Misi Selesai", str(self.total_missions)),
            ("Total Jarak Tempuh", f"{self.total_distance} cm  ({self.total_distance/100:.2f} m)"),
            ("Sisa Baterai ESP32", f"{self.bat_esp:.1f}%"),
            ("Sisa Baterai Motor", f"{self.bat_motor:.1f}%"),
        ]:
            fr = tk.Frame(w, bg=PANEL_BG); fr.pack(fill="x", padx=20, pady=2)
            tk.Label(fr, text=k, font=FONT_MAIN, fg=MUTED, bg=PANEL_BG,
                     width=24, anchor="w").pack(side="left", padx=8, pady=4)
            tk.Label(fr, text=v, font=FONT_BOLD, fg=TEXT, bg=PANEL_BG).pack(side="right", padx=8)
        tk.Button(w, text="TUTUP", font=FONT_BOLD, bg=CARD_BG, fg=TEXT,
                  bd=0, command=w.destroy).pack(pady=12)

    def _show_about(self):
        messagebox.showinfo("Tentang R2PB v4.0",
            "R2PB — Robot Pencari Buku Perpustakaan\n"
            "Versi: 4.0 (Track DFRobot + Auto Mission Flow)\n\n"
            "Alur Misi:\n"
            "  1. User cari buku via web\n"
            "  2. START MISSION → robot bergerak di track\n"
            "  3. Robot sampai → BERHENTI otomatis\n"
            "  4. Buku diambil user → konfirmasi web\n"
            "  5. Robot kembali ke BASE otomatis\n\n"
            "Track: DFRobot Line Follower Mat\n"
            "Sensor: BFD-1000 5-Channel\n"
            "Motor: Worm Gear DC + L298N Driver\n"
            "Kontrol: Wi-Fi ESP32 AP 192.168.4.1")


# ══════════════════════════════════════════════════════════════
if __name__ == "__main__":
    root = tk.Tk()
    root.update_idletasks()
    app = R2PBDashboard(root)
    root.lift()
    root.attributes("-topmost", True)
    root.attributes("-topmost", False)
    root.mainloop()