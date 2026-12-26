"""UAV Controller v2 - harita ortada, Configurations iki yanda, kamera haritanin kosesinde (HUD'lu).

Calistir:  python main.py

v2 eklemeleri (orijinal backup'a dokunmadan):
- Guvenlik: ARM onayi + pre-arm kontrolu, INIS (LAND) butonu, sesli alarmlar,
  baglanti yokken kilitli butonlar, STATUSTEXT'ler banner'da, geofence/failsafe
  parametrelerini cihaza yazma, kamikaze on kontrolu.
- Telemetri: yapay ufuk (roll/pitch), VSI, throttle, voltaj/hucre, ev mesafesi/yonu,
  GPS fix adi, CSV telemetri kaydi (kayitlar/telemetri_*.csv).
- UX: config.json kaliciligi, otomatik yeniden baglanma, ayri kamera bagla/kes,
  snapshot, F11 tam ekran, klavye kisayollari, offline harita modu, hata gunlugu.
- Altyapi: sysid filtresi (mav_link), thread-guvenli ping dongusu.
"""
import json
import os
import queue
import socket
import sys
import threading
import time
import tkinter as tk
import urllib.request
from tkinter import messagebox, simpledialog, ttk

import tkintermapview as tmv
from PIL import Image, ImageDraw, ImageTk

from mav_link import (FIX_NAMES, PLANE_MODES, MavLink, SENSOR_BARO, SENSOR_GPS, SENSOR_MAG, SENSOR_RC,
                      bearing_deg, detect_mavlink_port, dist_m, dist_to_polygon_m, list_serial_ports,
                      make_conn_string, mavlink)
from params_manager import ParamsTab
from vision import AMBER, RED, Camera, render_hud

try:
    import winsound
except ImportError:                                   # Linux/macOS: sesli alarm devre disi
    winsound = None

APP_DIR = os.path.dirname(os.path.abspath(__file__))
CFG_PATH = os.path.join(APP_DIR, "config.json")
KAYIT_DIR = os.path.join(APP_DIR, "kayitlar")

BG, PANEL, PANEL2, BORDER = "#0c0f16", "#161a22", "#10131a", "#2a2f3b"
TXT, MUTED, BLUE, GREEN, AMB, REDC = "#e6e9ef", "#8a93a3", "#2563eb", "#3fb950", "#f5a524", "#f85149"
F, FS, FB = ("Segoe UI", 10), ("Segoe UI", 9), ("Segoe UI", 10, "bold")

CONN_TYPES = ["Telemetri (Seri)", "UDP (MP yönlendirme)", "TCP (MP)"]
CONN_DEFAULT = {CONN_TYPES[0]: "Otomatik", CONN_TYPES[1]: "14550", CONN_TYPES[2]: "127.0.0.1:5760"}
FS_ACT = {"Devam": 0, "RTL": 1, "Glide": 2}
TILES = {"Harita": "https://a.tile.openstreetmap.org/{z}/{x}/{y}.png",
         "Uydu": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}"}
CAM_SIZES = [(360, 270), (560, 420)]
# Ucus izi (Mission Planner benzeri): ARMED kirmizi, DISARMED gri
TRAIL_COLORS = {True: "#f85149", False: "#8a93a3"}
TRAIL_MAX_PTS = 3000          # segment basina en fazla nokta (bellek/performans siniri)
TRAIL_MIN_STEP_M = 2.0        # yeni nokta eklemek icin minimum yer degistirme (m)
TRAIL_TELEPORT_M = 5000.0     # bu mesafeden buyuk atlama = yeni oturum, cizgi kesilir
DEFAULTS = dict(ctype=CONN_TYPES[0], port="Otomatik", baud="Otomatik", server="192.168.1.10:5000", cam="0",
                mode="GUIDED", takeoff="80", lat="39.9052", lon="41.2368", kalt="5", gf_warn="50",
                batt="25", fs="RTL", rtl_alt="100", gf_max="120", gf_min="15")


def load_cfg():
    try:
        with open(CFG_PATH, encoding="utf-8") as fh:
            data = json.load(fh)
        return data if isinstance(data, dict) else {}
    except Exception:                                 # dosya yok / bozuk: varsayilanlar
        return {}


def btn(parent, text, cmd, kind="n", **kw):
    bg = {"n": "#1f2430", "p": BLUE, "d": "#7f1d1d"}[kind]
    return tk.Button(parent, text=text, command=cmd, bg=bg, fg=TXT, activebackground=bg, activeforeground=TXT,
                     relief="flat", bd=0, padx=10, pady=6, font=F, cursor="hand2", highlightthickness=1,
                     highlightbackground=BORDER, **kw)


def card(parent, title):
    f = tk.Frame(parent, bg=PANEL, highlightbackground=BORDER, highlightthickness=1)
    tk.Label(f, text=title.upper(), bg=PANEL, fg=MUTED, font=FS).pack(anchor="w", padx=12, pady=(10, 2))
    return f


def field(parent, label, var, values=None, cmd=None):
    tk.Label(parent, text=label, bg=PANEL, fg=MUTED, font=FS).pack(anchor="w", padx=12, pady=(6, 0))
    if values:
        w = ttk.Combobox(parent, textvariable=var, values=values, state="readonly", font=F)
        if cmd:
            w.bind("<<ComboboxSelected>>", lambda _e: cmd())
    else:
        w = ttk.Entry(parent, textvariable=var, font=F)
    w.pack(fill="x", padx=12, pady=(2, 0))
    return w


def add(w, pady=(8, 0)):
    w.pack(fill="x", padx=12, pady=pady)
    return w


def uav_icon(hdg):
    im = Image.new("RGBA", (44, 44))
    ImageDraw.Draw(im).polygon([(22, 3), (36, 39), (22, 30), (8, 39)], fill="#3fb950", outline="#0b3d1a")
    return ImageTk.PhotoImage(im.rotate(-hdg, resample=Image.BICUBIC))


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.cfg = load_cfg()
        self.title("UAV Controller v2")
        self.geometry(self.cfg.get("geometry", "1440x860"))
        self.minsize(1100, 680)
        self.configure(bg=BG)
        self._style()
        self.q = queue.Queue()
        self.link = MavLink(log=lambda m: self.ui(lambda: self.notice(m)))
        self.cam = Camera()
        self.wps, self.wp_markers, self.wp_path = [], [], None
        self.approach_pt, self.approach_marker = None, None
        self.fence, self.fence_mode, self.fence_path = [], False, None
        self.uav_marker, self.uav_hdg, self.follow_done = None, -999, False
        self.home_marker = None
        self.trail_pts, self.trail_paths, self.trail_path = [], [], None
        self.trail_seg_armed, self.trail_last = None, None
        self.notice_txt, self.notice_until = "", 0
        self.ping, self.batt_rtl_done, self.motor_ok = None, False, False
        self.cam_idx, self.hud, self._pcount = 0, {}, 0
        self.cam_main = False
        self._cam_drag = {"active": False, "dx": 0, "dy": 0}
        self._last_hover_coords = (39.9052, 41.2368)
        self.cam_on, self.offline, self.tiles = False, False, "Harita"
        self.want_link, self._conn_str, self._conn_baud = False, "", "57600"
        self._reconn_t, self._reconn_tries = 0.0, 0
        self._alarm_t = {}
        self._last_status_idx, self._was_linked = 0, False
        self._log_t, self._log_path = 0.0, None
        self.err_log = []
        vals = {k: self.cfg.get(k, d) for k, d in DEFAULTS.items()}
        self.v = {k: tk.StringVar(value=str(d)) for k, d in vals.items()}
        self._server_str = self.v["server"].get().strip()
        self.v["server"].trace_add("write", lambda *_a: setattr(self, "_server_str", self.v["server"].get().strip()))
        self._topbar()
        self.body = tk.Frame(self, bg=BG)
        self.body.pack(fill="both", expand=True)
        self.params_tab = ParamsTab(
            self.body,
            self.link,
            self.notice,
            colors={"BG": BG, "PANEL": PANEL, "BORDER": BORDER, "TXT": TXT, "MUTED": MUTED, "BLUE": BLUE, "AMB": AMB},
            fonts={"F": F, "FS": FS},
        )
        self.pages = {
            "Harita": self._page_map(),
            "Testler": self._page_test(),
            "Parametreler": self.params_tab.frame,
        }
        self.show("Harita")
        self._bind_keys()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        threading.Thread(target=self._ping_loop, daemon=True).start()
        self.after(200, self.tick)
        self.after(60, self.cam_tick)
        if sys.version_info >= (3, 13):
            self.after(1500, lambda: self.notice(
                "Not: Python 3.13+ bazi paketlerle sorun cikarabilir; 3.11/3.12 onerilir", 10))

    # ------------------------------------------------------------------ yardimcilar
    def save_cfg(self):
        data = {k: var.get() for k, var in self.v.items()}
        data["geometry"] = self.geometry()
        data["auto_reconnect"] = bool(self.auto_reconn.get())
        data["tiles"] = self.tiles
        try:
            data["map_lat"], data["map_lon"] = self.map.get_position()
            data["map_zoom"] = self.map.get_zoom()
        except Exception:                                           # noqa: BLE001
            pass
        try:
            with open(CFG_PATH, "w", encoding="utf-8") as fh:
                json.dump(data, fh, indent=2, ensure_ascii=False)
        except Exception as e:                                      # noqa: BLE001
            self.log_err(f"config.json yazilamadi: {e}")

    def _style(self):
        s = ttk.Style(self)
        s.theme_use("clam")
        s.configure(".", background=PANEL, foreground=TXT, fieldbackground=PANEL2, bordercolor=BORDER)
        s.configure("TCombobox", arrowcolor=TXT, padding=4)
        s.map("TCombobox", fieldbackground=[("readonly", PANEL2)], selectbackground=[("readonly", PANEL2)])
        s.configure("Treeview", background=PANEL, fieldbackground=PANEL, foreground=TXT, rowheight=26, font=F)
        s.configure("Treeview.Heading", background="#1c212c", foreground=MUTED, font=FB, relief="flat")
        s.map("Treeview", background=[("selected", "#263248")])

    def ui(self, fn):
        self.q.put(fn)

    def notice(self, txt, secs=6):
        self.notice_txt, self.notice_until = txt, time.time() + secs

    def log_err(self, txt):
        self.err_log.append((time.time(), txt))
        del self.err_log[:-200]

    def show(self, name):
        self.cur = name
        for k, f in self.pages.items():
            f.pack_forget()
        self.pages[name].pack(fill="both", expand=True)
        for k, b in self.tabs.items():
            b.configure(bg=PANEL if k == name else BG, fg=TXT if k == name else MUTED)
        if name == "Testler":
            self.update_test()
        elif name == "Parametreler":
            self.params_tab.refresh()

    def _bind_keys(self):
        def key(fn):
            def handler(_e=None):
                w = self.focus_get()
                if isinstance(w, (tk.Entry, ttk.Entry, ttk.Combobox, tk.Text)):
                    return
                fn()
            return handler
        self.bind("<F11>", key(self.toggle_fullscreen))
        self.bind("<Escape>", key(self.emergency_rtl))
        for k in ("f", "F"):
            self.bind(f"<KeyPress-{k}>", key(self.focus_uav))
        for k in ("r", "R"):
            self.bind(f"<KeyPress-{k}>", key(self.toggle_rec))

    def toggle_fullscreen(self):
        self.attributes("-fullscreen", not self.attributes("-fullscreen"))

    def emergency_rtl(self):
        if messagebox.askyesno("Acil RTL", "RTL (eve don) komutu gonderilsin mi?", parent=self):
            self.link.set_mode("RTL")
            self.notice("Acil RTL gonderildi")

    def _topbar(self):
        bar = tk.Frame(self, bg=BG, height=42)
        bar.pack(fill="x", padx=10, pady=(8, 0))
        self.tabs = {}
        for n in ("Harita", "Testler", "Parametreler"):
            b = tk.Button(bar, text=n, relief="flat", bd=0, font=F, padx=14, pady=6, cursor="hand2", highlightthickness=0,
                          command=lambda name=n: self.show(name))
            b.pack(side="left", padx=(0, 4))
            self.tabs[n] = b
        self.chips = {}
        for n in ("Sunucu", "Cihaz", "GPS", "Mod", "ARM", "Pil", "Volt"):
            c = tk.Label(bar, text=n, bg=PANEL, fg=TXT, font=FS, padx=10, pady=5, highlightthickness=1,
                         highlightbackground=BORDER)
            c.pack(side="right", padx=(4, 0))
            self.chips[n] = c

    # ------------------------------------------------------------------ harita sayfasi
    def _page_map(self):
        p = tk.Frame(self.body, bg=BG)
        left = tk.Frame(p, bg=BG, width=250)
        left.pack(side="left", fill="y", padx=(10, 0), pady=10)
        left.pack_propagate(False)
        right = tk.Frame(p, bg=BG, width=260)
        right.pack(side="right", fill="y", padx=(0, 10), pady=10)
        right.pack_propagate(False)

        c = card(left, "Bağlantı")
        add(c, (0, 0))
        field(c, "Tür", self.v["ctype"], CONN_TYPES, self.on_ctype)
        ports = ["Otomatik"] + list_serial_ports()
        self.cb_port = field(c, "Port / Adres", self.v["port"], ports)
        self.cb_port.configure(state="normal")
        self._baud_w = field(c, "Baud (seri)", self.v["baud"],
                             ["Otomatik", "57600", "115200", "921600", "38400", "19200", "9600"])
        self._baud_row = self._baud_w.master
        self._server_w = field(c, "Sunucu IP:Port", self.v["server"])
        self._server_row = self._server_w.master
        field(c, "Kamera kaynağı (0 / rtsp://…)", self.v["cam"])
        self.b_conn = btn(c, "Bağlan", self.toggle_connect, "p")
        add(self.b_conn, (10, 6))
        self.auto_reconn = tk.BooleanVar(value=bool(self.cfg.get("auto_reconnect", True)))
        tk.Checkbutton(c, text="Otomatik yeniden bağlan", variable=self.auto_reconn, bg=PANEL, fg=TXT,
                       selectcolor=PANEL2, activebackground=PANEL, activeforeground=TXT, font=FS, anchor="w",
                       highlightthickness=0, bd=0).pack(fill="x", padx=8, pady=(2, 0))
        r = tk.Frame(c, bg=PANEL)
        add(r, (6, 12))
        self.b_cam = btn(r, "Kamera bağla", self.toggle_cam)
        self.b_cam.pack(side="left", fill="x", expand=True, padx=(0, 4))
        btn(r, "Snapshot", self.snapshot).pack(side="left", fill="x", expand=True, padx=(4, 0))

        c = card(left, "Uçuş")
        add(c, (10, 0))
        r = tk.Frame(c, bg=PANEL)
        add(r)
        self.b_arm = btn(r, "ARM", self.arm_on, "p")
        self.b_arm.pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.b_disarm = btn(r, "DISARM", self.arm_off, "d")
        self.b_disarm.pack(side="left", fill="x", expand=True, padx=(4, 0))
        self.cb_mode = field(c, "Uçuş modu", self.v["mode"], PLANE_MODES,
                             lambda: self.link.set_mode(self.v["mode"].get()))
        field(c, "Takeoff irtifası (m)", self.v["takeoff"])
        self.b_takeoff = add(btn(c, "Takeoff (GUIDED)", self.do_takeoff))
        r = tk.Frame(c, bg=PANEL)
        add(r, (8, 6))
        self.b_rtl = btn(r, "RTL", lambda: self.link.set_mode("RTL"))
        self.b_rtl.pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.b_loiter = btn(r, "Loiter", lambda: self.link.set_mode("LOITER"))
        self.b_loiter.pack(side="left", fill="x", expand=True, padx=(4, 0))
        self.b_land = btn(c, "İNİŞ (LAND)", self.land_now, "d")
        add(self.b_land, (8, 12))

        c = card(right, "Kamikaze")
        add(c, (0, 0))
        field(c, "Hedef enlem (lat)", self.v["lat"])
        field(c, "Hedef boylam (lon)", self.v["lon"])
        field(c, "Hedef irtifa (m)", self.v["kalt"])
        add(btn(c, "Koordinatı sunucudan al", self.fetch_target))
        add(btn(c, "Kamikaze başlat", self.start_kamikaze, "p"))
        add(btn(c, "Görevi zorla bitir (RTL)", self.abort_mission, "d"), (8, 12))

        c = card(right, "Geofence & Failsafe")
        add(c, (10, 0))
        field(c, "Sınır uyarı mesafesi (m)", self.v["gf_warn"])
        field(c, "Pil RTL eşiği (%)", self.v["batt"])
        field(c, "Bağlantı kopunca", self.v["fs"], list(FS_ACT))
        field(c, "RTL irtifası (m)", self.v["rtl_alt"])
        field(c, "Geofence min irtifa (m)", self.v["gf_min"])
        field(c, "Geofence maks irtifa (m)", self.v["gf_max"])
        self.b_fence_up = btn(c, "Geofence'i cihaza yaz", self.upload_fence)
        add(self.b_fence_up, (8, 4))
        self.b_failsafe = btn(c, "Failsafe'i cihaza yaz", self.apply_failsafe)
        add(self.b_failsafe, (4, 12))

        self.center_box = tk.Frame(p, bg=BG)
        self.center_box.pack(side="left", fill="both", expand=True, padx=10, pady=10)
        self.map = tmv.TkinterMapView(self.center_box, corner_radius=0)
        self.map.place(relx=0, rely=0, relwidth=1, relheight=1)
        self.map.set_position(self.cfg.get("map_lat", 39.9052), self.cfg.get("map_lon", 41.2368))
        self.map.set_zoom(self.cfg.get("map_zoom", 14))
        if self.cfg.get("tiles") == "Uydu":
            self.tiles = "Uydu"
            self.map.set_tile_server(TILES["Uydu"])
        self.map.add_left_click_map_command(self.on_left_click)
        self.map.canvas.bind("<Motion>", self._on_map_hover, add="+")

        # Harita uzerindeki konum / sag tik yardim etiketi
        self.coord_lbl = tk.Label(
            self.map,
            text="Konum: 39.9052, 41.2368 · sağ tık: menü",
            bg="#10131a", fg=TXT, font=FS, padx=10, pady=5,
            highlightthickness=1, highlightbackground=BORDER,
        )
        self.coord_lbl.place(x=10, y=10)

        # Genisletilmis sag tik menusu
        self._register_map_context_menu()
        # tkintermapview'in varsayilan "Copy Coordinates" (Coordinates copied to clipboard) menusunu kaldir
        if hasattr(self.map, "right_click_menu_commands"):
            self.map.right_click_menu_commands = [
                cmd for cmd in self.map.right_click_menu_commands
                if "copy" not in str(cmd.get("label", "")).lower()
                and "clipboard" not in str(cmd.get("label", "")).lower()
            ]
        self.banner = tk.Label(self.center_box, text="", font=FB, padx=14, pady=6, bd=1, relief="solid")
        self.cam_box = tk.Frame(self.center_box, bg="#000", highlightbackground="#3a4050", highlightthickness=1)
        self.cam_box.place(relx=1.0, x=-10, y=10, anchor="ne")
        self.cam_label = tk.Label(self.cam_box, bg="#000", bd=0, cursor="fleur")
        self.cam_label.pack()
        self._bind_cam_drag(self.cam_label)
        self.cam_label.bind("<Double-Button-1>", lambda _e: self.toggle_cam_size())

        cb = tk.Frame(self.cam_box, bg="#0c0f16", cursor="fleur")
        cb.pack(fill="x")
        self._bind_cam_drag(cb)
        self.b_rec = tk.Button(cb, text="Kayıt aç/kapat", command=self.toggle_rec, bg="#1f2430", fg=TXT, relief="flat",
                               font=FS, bd=0, padx=8, pady=3, cursor="hand2")
        self.b_rec.pack(side="left", padx=4, pady=3)
        tk.Button(cb, text="Büyüt / küçült", command=self.toggle_cam_size, bg="#1f2430", fg=TXT, relief="flat", font=FS,
                  bd=0, padx=8, pady=3, cursor="hand2").pack(side="right", padx=4, pady=3)
        tk.Button(cb, text="Yer Değiştir", command=self.swap_cam_map, bg="#1f2430", fg=TXT, relief="flat", font=FS,
                  bd=0, padx=8, pady=3, cursor="hand2").pack(side="right", padx=4, pady=3)

        bl = tk.Frame(self.map, bg=BG)
        bl.place(x=10, rely=1.0, y=-10, anchor="sw")
        st = tk.Frame(bl, bg=BG)
        st.pack(anchor="w", pady=(0, 6))
        self.stats = {}
        for n in ("HIZ", "İRT", "WP"):
            self.stats[n] = tk.Label(st, text=n, bg="#10131a", fg=TXT, font=F, padx=10, pady=6, highlightthickness=1,
                                     highlightbackground=BORDER)
            self.stats[n].pack(side="left", padx=(0, 6))
        self.b_msg = btn(st, "Günlük (0)", self.show_log)
        self.b_msg.pack(side="left")
        row = tk.Frame(bl, bg=BG)
        row.pack(anchor="w")
        self.b_fence = btn(row, "Geofence çiz", self.toggle_fence)
        for w in (btn(row, "İHA'ya odakla", self.focus_uav), self.b_fence, btn(row, "Rota temizle", self.clear_route),
                  btn(row, "Rotayı yükle", self.upload_route), btn(row, "Harita / Uydu", self.toggle_tiles)):
            w.pack(side="left", padx=(0, 6))
        self.b_offline = btn(row, "Offline harita", self.toggle_offline)
        self.b_offline.pack(side="left", padx=(0, 6))
        self.on_ctype(init=True)
        return p

    def _on_map_hover(self, event):
        try:
            lat, lon = self.map.convert_canvas_coords_to_decimal_degree(event.x, event.y)
            self._last_hover_coords = (lat, lon)
            self.coord_lbl.configure(text=f"Konum: {lat:.4f}, {lon:.4f} · sağ tık: menü")
        except Exception:                               # noqa: BLE001
            pass

    def _register_map_context_menu(self):
        self.map.add_right_click_menu_command(label="Buraya git (Fly To Here)", command=self.ctx_goto, pass_coords=True)
        self.map.add_right_click_menu_command(label="Waypoint ekle", command=self.ctx_wp, pass_coords=True)
        self.map.add_right_click_menu_command(label="Loiter · süresiz", command=self.ctx_loiter_indef, pass_coords=True)
        self.map.add_right_click_menu_command(label="Loiter · N tur / süreli...", command=self.ctx_loiter_n, pass_coords=True)
        self.map.add_right_click_menu_command(label="RTL · Eve dön", command=self.ctx_rtl, pass_coords=False)
        self.map.add_right_click_menu_command(label="Uçuş izini temizle", command=self.clear_trail, pass_coords=False)
        self.map.add_right_click_menu_command(label="Takeoff buraya", command=self.ctx_takeoff_here, pass_coords=True)
        self.map.add_right_click_menu_command(label="Land buraya", command=self.ctx_land_here, pass_coords=True)
        self.map.add_right_click_menu_command(label="İniş yaklaşması belirle", command=self.ctx_approach, pass_coords=True)
        self.map.add_right_click_menu_command(label="Waypoint sil / taşı (WP üzerinde)", command=self.ctx_wp_edit,
                                              pass_coords=True)

    # ------------------------------------------------------------------ sag tik aksiyonlari
    def ctx_goto(self, c):
        alt = self.num("takeoff", 80)
        self.link.set_mode("GUIDED")
        self.after(150, lambda: self.link.goto(c[0], c[1], alt))
        self.notice(f"Fly To Here: {c[0]:.4f}, {c[1]:.4f} ({alt:.0f} m)")

    def ctx_wp(self, c):
        self.wps.append((c[0], c[1]))
        self.draw_route()
        self.notice(f"WP{len(self.wps)} eklendi")

    def ctx_loiter_indef(self, c):
        alt = self.num("takeoff", 80)
        self.link.set_mode("GUIDED")
        self.after(150, lambda: self.link.goto(c[0], c[1], alt))
        self.after(350, lambda: self.link.set_mode("LOITER"))
        self.notice(f"Loiter (süresiz): {c[0]:.4f}, {c[1]:.4f}")

    def ctx_loiter_n(self, c):
        ans = simpledialog.askstring(
            "Loiter · N Tur / Süreli",
            "Tur sayısı (örn. 3) veya '30s' / '30 sn' formatında süre girin:",
            initialvalue="2",
            parent=self,
        )
        if not ans:
            return
        raw = ans.strip().lower()
        alt = self.num("takeoff", 80)
        self.link.set_mode("GUIDED")
        self.after(150, lambda: self.link.goto(c[0], c[1], alt))
        if raw.endswith(("s", "sn", "sec")):
            num_part = "".join(ch for ch in raw if ch.isdigit() or ch == ".")
            secs = float(num_part) if num_part else 30.0
            self.after(350, lambda: self.link.set_mode("LOITER"))
            self.after(int(secs * 1000), lambda: self.link.set_mode("AUTO") if self.wps else self.link.set_mode("LOITER"))
            self.notice(f"Loiter ({secs:.0f} sn): {c[0]:.4f}, {c[1]:.4f}")
        else:
            try:
                turns = max(1, int(float(raw)))
            except ValueError:
                turns = 1
            self.after(350, lambda: self.link.set_mode("LOITER"))
            self.notice(f"Loiter ({turns} tur): {c[0]:.4f}, {c[1]:.4f}")

    def ctx_rtl(self):
        self.link.set_mode("RTL")
        self.notice("RTL · Eve dön komutu gönderildi")

    def ctx_takeoff_here(self, c):
        alt = self.num("takeoff", 80)
        self.v["lat"].set(f"{c[0]:.6f}")
        self.v["lon"].set(f"{c[1]:.6f}")
        self.link.set_mode("GUIDED")
        self.after(200, lambda: self.link.takeoff(alt))
        self.notice(f"Takeoff buraya ({alt:.0f} m): {c[0]:.4f}, {c[1]:.4f}")

    def ctx_land_here(self, c):
        self.link.land(c[0], c[1])
        self.notice(f"Land buraya: {c[0]:.4f}, {c[1]:.4f}")

    def ctx_approach(self, c):
        ans = simpledialog.askstring(
            "İniş Yaklaşması Belirle",
            "İniş yaklaşma koordinatı (Enlem, Boylam):",
            initialvalue=f"{c[0]:.6f}, {c[1]:.6f}",
            parent=self,
        )
        if not ans:
            return
        try:
            parts = [float(x.strip()) for x in ans.replace(";", ",").split(",")]
            lat, lon = parts[0], parts[1]
        except Exception:                                   # noqa: BLE001
            self.notice("Geçersiz koordinat formatı")
            return
        self.approach_pt = (lat, lon)
        if self.approach_marker:
            self.approach_marker.delete()
        self.approach_marker = self.map.set_marker(lat, lon, text="APP")
        self.notice(f"İniş yaklaşması belirlendi: {lat:.4f}, {lon:.4f}")

    def ctx_wp_edit(self, c):
        if not self.wps:
            self.notice("Düzenlenecek waypoint yok")
            return
        def _wp_ll(w):
            return (w["lat"], w["lon"]) if isinstance(w, dict) else (w[0], w[1])
        best_idx = min(range(len(self.wps)), key=lambda i: dist_m(c[0], c[1], *_wp_ll(self.wps[i])))
        win = tk.Toplevel(self)
        win.title(f"WP{best_idx + 1} · Waypoint Türü / İşlem")
        win.geometry("320x360")
        win.configure(bg=BG)
        tk.Label(win, text=f"WP{best_idx + 1} için işlem veya tür seçin:", bg=BG, fg=TXT, font=FB).pack(pady=(10, 6))
        wp_types = [
            ("WAYPOINT (Normal)", mavlink.MAV_CMD_NAV_WAYPOINT, "WP"),
            ("LOITER_UNLIM (Süresiz Dön)", mavlink.MAV_CMD_NAV_LOITER_UNLIM, "L-∞"),
            ("LOITER_TURNS (N Tur Dön)", mavlink.MAV_CMD_NAV_LOITER_TURNS, "L-N"),
            ("LOITER_TIME (Süreli Dön)", mavlink.MAV_CMD_NAV_LOITER_TIME, "L-T"),
            ("RETURN_TO_LAUNCH (RTL)", mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, "RTL"),
            ("LAND (İniş)", mavlink.MAV_CMD_NAV_LAND, "LAND"),
            ("TAKEOFF (Kalkış)", mavlink.MAV_CMD_NAV_TAKEOFF, "TKF"),
        ]
        def set_type(cmd, lbl):
            la, lo = _wp_ll(self.wps[best_idx])
            alt = self.num("takeoff", 80)
            p1 = 0
            if cmd == mavlink.MAV_CMD_NAV_LOITER_TURNS:
                p1 = 2
            elif cmd == mavlink.MAV_CMD_NAV_LOITER_TIME:
                p1 = 30
            self.wps[best_idx] = {"lat": la, "lon": lo, "alt": alt, "cmd": cmd, "p1": p1, "label": lbl}
            self.draw_route()
            self.notice(f"WP{best_idx + 1} türü: {lbl}")
            win.destroy()
        for text, cmd, lbl in wp_types:
            btn(win, text, lambda cm=cmd, lb=lbl: set_type(cm, lb)).pack(fill="x", padx=14, pady=2)
        def move_wp():
            la, lo = c[0], c[1]
            if isinstance(self.wps[best_idx], dict):
                self.wps[best_idx]["lat"], self.wps[best_idx]["lon"] = la, lo
            else:
                self.wps[best_idx] = (la, lo)
            self.draw_route()
            self.notice(f"WP{best_idx + 1} taşındı")
            win.destroy()
        def del_wp():
            self.wps.pop(best_idx)
            self.draw_route()
            self.notice(f"WP{best_idx + 1} silindi")
            win.destroy()
        btn(win, "Sağ tıklanan konuma TAŞI", move_wp, "p").pack(fill="x", padx=14, pady=(8, 2))
        btn(win, "Waypoint SİL", del_wp, "d").pack(fill="x", padx=14, pady=2)

    # ------------------------------------------------------------------ kamera surukleme
    def _bind_cam_drag(self, widget):
        widget.bind("<ButtonPress-1>", self._on_cam_press)
        widget.bind("<B1-Motion>", self._on_cam_motion)
        widget.bind("<ButtonRelease-1>", self._on_cam_release)

    def _on_cam_press(self, event):
        self.map.update_idletasks()
        self.cam_box.update_idletasks()
        bx = self.cam_box.winfo_x()
        by = self.cam_box.winfo_y()
        self.cam_box.place_configure(relx=0.0, rely=0.0, anchor="nw", x=bx, y=by)
        self._cam_drag["active"] = True
        self._cam_drag["dx"] = event.x_root - bx
        self._cam_drag["dy"] = event.y_root - by

    def _on_cam_motion(self, event):
        if not self._cam_drag["active"]:
            return
        mw = max(1, self.map.winfo_width())
        mh = max(1, self.map.winfo_height())
        cw = self.cam_box.winfo_width()
        ch = self.cam_box.winfo_height()
        nx = max(4, min(mw - cw - 4, event.x_root - self._cam_drag["dx"]))
        ny = max(4, min(mh - ch - 4, event.y_root - self._cam_drag["dy"]))
        self.cam_box.place_configure(x=nx, y=ny)

    def _on_cam_release(self, _event):
        self._cam_drag["active"] = False

    # ------------------------------------------------------------------ TESTLER
    def _page_test(self):
        p = tk.Frame(self.body, bg=BG)
        c = card(p, "Uçuş öncesi kontrol")
        c.place(x=10, y=10, width=460)
        self.pre = {}
        for n in ("GPS", "Pusula", "Barometre", "Pil", "RC sinyali", "Kamera", "Sunucu ping",
                  "Geofence yüklü", "Ev noktası"):
            r = tk.Frame(c, bg=PANEL)
            r.pack(fill="x", padx=12, pady=4)
            tk.Label(r, text=n, bg=PANEL, fg=TXT, font=F).pack(side="left")
            self.pre[n] = tk.Label(r, text="-", bg=PANEL, fg=MUTED, font=FB)
            self.pre[n].pack(side="right")
        add(btn(c, "Hepsini kontrol et", self.update_test, "p"), (10, 12))

        c2 = card(p, "Servo / motor testi")
        c2.place(x=490, y=10, width=460)
        tk.Label(c2, text="UYARI  Test için İHA yerde, DISARM ve pervane güvenli olmalı.", bg="#5a3e08", fg="#ffe9b8",
                 font=FB, wraplength=400, padx=10, pady=8, highlightthickness=1, highlightbackground=AMB).pack(
            fill="x", padx=12, pady=6)
        self.servo_pwm = {}
        for name, ch, start, step in (("Aileron", 1, 1500, 100), ("Elevatör", 2, 1500, 100), ("Rudder", 4, 1500, 100),
                                      ("Motor", 3, 1000, 50)):
            self.servo_pwm[ch] = start
            r = tk.Frame(c2, bg=PANEL)
            r.pack(fill="x", padx=12, pady=4)
            lab = tk.Label(r, text=f"{name} (kanal {ch}) · {start} µs", bg=PANEL, fg=TXT, font=F)
            lab.pack(side="left")
            for sym, sgn in (("+", 1), ("−", -1)):
                btn(r, sym, lambda ch=ch, name=name, step=step, sgn=sgn, lab=lab: self.servo_step(ch, name, step * sgn, lab)
                    ).pack(side="right", padx=2)
        tk.Label(c2, text="Kanal numaraları SERVOx_FUNCTION ayarına göre değişebilir.", bg=PANEL, fg=MUTED,
                 font=FS).pack(anchor="w", padx=12, pady=(6, 12))
        return p

    def servo_step(self, ch, name, delta, lab):
        snap = self.link.snapshot()
        if snap["armed"]:
            return messagebox.showwarning("Servo testi", "İHA ARMED. Test için önce DISARM edin.", parent=self)
        if name == "Motor" and not self.motor_ok:
            if not messagebox.askyesno("Motor testi", "Pervane çıkarıldı / güvenli mi?", parent=self):
                return
            self.motor_ok = True
        self.servo_pwm[ch] = max(1000, min(2000, self.servo_pwm[ch] + delta))
        self.link.servo(ch, self.servo_pwm[ch])
        extra = f" · %{(self.servo_pwm[ch] - 1000) // 10}" if name == "Motor" else ""
        lab.configure(text=f"{name} (kanal {ch}) · {self.servo_pwm[ch]} µs{extra}")

    @staticmethod
    def _hex(col):
        return col if isinstance(col, str) else "#%02x%02x%02x" % col

    def update_test(self):
        s = self.link.snapshot()
        linked = s["link"]
        sp, sh = s["sens_present"], s["sens_health"]

        def sens_state(bit):
            if not linked:
                return ("Bağlantı yok", MUTED)
            return ("✓ Sağlıklı", GREEN) if (sp & bit and sh & bit) else ("✕ Yok / Hatalı", REDC)

        if s["batt"] is None:
            batt_row = ("Bağlantı yok" if not linked else "-", MUTED)
        elif s["batt"] >= 40:
            batt_row = (f"%{s['batt']} ✓", GREEN)
        else:
            batt_row = (f"%{s['batt']} ⚠ Düşük", AMB)

        if self.cam.res[0]:
            fps_ok = self.cam.fps >= 15
            cam_row = (f"{self.cam.res[0]}×{self.cam.res[1]} · {self.cam.fps:.0f} FPS" + ("" if fps_ok else " ⚠ Düşük"),
                       GREEN if fps_ok else AMB)
        else:
            cam_row = (self.cam.error or "Kamera kapalı", AMB)

        if self.ping is None:
            ping_row = ("✕ Yok", REDC)
        else:
            ping_row = (f"{self.ping:.0f} ms", GREEN if self.ping < 150 else AMB)

        fix_name = FIX_NAMES.get(s["fix"], "?")
        home_ok = s.get("home_lat") is not None
        rows = {
            "GPS": ((f"{s['sats']} uydu · {fix_name} · HDOP {s['hdop']:.1f} ✓", GREEN) if (linked and s["fix"] >= 3)
                    else (("Bağlantı yok", MUTED) if not linked else (f"{s['sats']} uydu · {fix_name}", REDC))),
            "Pusula": sens_state(SENSOR_MAG),
            "Barometre": sens_state(SENSOR_BARO),
            "Pil": batt_row,
            "RC sinyali": sens_state(SENSOR_RC),
            "Kamera": cam_row,
            "Sunucu ping": ping_row,
            "Geofence yüklü": (f"✓ ({len(self.fence)} nokta)", GREEN) if len(self.fence) >= 3
            else ("✕ Eksik (<3 nokta)", REDC),
            "Ev noktası": (("✓ Alındı", GREEN) if home_ok else (("✕ Yok", REDC) if linked else ("Bağlantı yok", MUTED))),
        }
        for n, (t, col) in rows.items():
            self.pre[n].configure(text=t, fg=self._hex(col))

    # ------------------------------------------------------------------ baglanti / ucus
    def on_ctype(self, init=False):
        ct = self.v["ctype"].get()
        if not init:
            self.v["port"].set(CONN_DEFAULT[ct])
        is_serial = ct.startswith("Telemetri")
        if is_serial:
            self._server_row.pack_forget()
            self._baud_row.pack(fill="x", padx=8, pady=(5, 0))
        else:
            self._baud_row.pack_forget()
            self._server_row.pack(fill="x", padx=8, pady=(5, 0))

    def toggle_connect(self):
        if self.link.running:
            self.want_link = False
            self._reconn_tries = 0
            self.link.disconnect()
            self.clear_trail()
            self.b_conn.configure(text="Bağlan", bg=BLUE)
            self.notice("Bağlantı kesildi")
            return
        self.want_link = True
        self._reconn_tries = 0
        self.clear_trail()                              # yeni oturum: temiz harita
        ctype = self.v["ctype"].get()
        port_val = self.v["port"].get().strip()
        baud_val = self.v["baud"].get().strip()

        def start_conn(p_str, b_str):
            conn = make_conn_string(ctype, p_str)
            self._conn_str, self._conn_baud = conn, b_str
            self.b_conn.configure(text="Bağlanıyor...", bg="#374151")

            def done(ok, err):
                self.ui(lambda: (
                    self.b_conn.configure(text="Kes" if ok else "Bağlan", bg="#7f1d1d" if ok else BLUE),
                    self.notice(f"Bağlantı hatası: {err}" if not ok else "MAVLink bağlantısı hazır")
                ))

            self.link.connect(conn, b_str, done)
            if not self.cam_on:
                self.toggle_cam()

        if ctype.startswith("Telemetri") and (port_val.lower() == "otomatik" or baud_val.lower() == "otomatik"):
            self.b_conn.configure(text="Port aranıyor...", bg="#374151")
            self.notice("Seri port ve baud otomatik aranıyor...")

            def auto_work():
                p, b = detect_mavlink_port()
                if not p:
                    self.ui(lambda: (
                        self.b_conn.configure(text="Bağlan", bg=BLUE),
                        self.notice("Otomatik MAVLink portu bulunamadı")
                    ))
                    return
                self.ui(lambda: (
                    self.v["port"].set(p),
                    self.v["baud"].set(b),
                    start_conn(p, b)
                ))

            threading.Thread(target=auto_work, daemon=True).start()
        else:
            start_conn(port_val, "57600" if baud_val.lower() == "otomatik" else baud_val)

    def _reconnect(self):
        conn, baud = self._conn_str, self._conn_baud
        if not conn:
            return
        self.link.disconnect()
        self.link.connect(conn, baud)

    def num(self, key, default=0.0):
        try:
            return float(self.v[key].get().replace(",", "."))
        except Exception:                               # noqa: BLE001
            return default

    def prearm_problems(self, s):
        probs = []
        if not s["link"]:
            probs.append("Cihaz bağlı değil")
            return probs
        if s["fix"] < 3:
            probs.append(f"GPS fix yok ({FIX_NAMES.get(s['fix'], '?')}, {s['sats']} uydu)")
        if s["batt"] is not None and s["batt"] < 30:
            probs.append(f"Pil düşük (%{s['batt']})")
        sp, sh = s["sens_present"], s["sens_health"]
        for name, bit in (("Pusula", SENSOR_MAG), ("Barometre", SENSOR_BARO), ("RC sinyali", SENSOR_RC)):
            if not (sp & bit and sh & bit):
                probs.append(f"{name} yok / hatalı")
        return probs

    def arm_on(self):
        s = self.link.snapshot()
        if not s["link"]:
            self.notice("ARM için cihaz bağlı değil", 5)
            return
        probs = self.prearm_problems(s)
        if probs:
            if not messagebox.askyesno("Pre-arm uyarıları",
                                       "Aşağıdaki kontroller başarısız:\n\n- " + "\n- ".join(probs) +
                                       "\n\nYine de ARM edilsin mi?", parent=self):
                return
        elif not messagebox.askyesno("ARM", "Motorlar ARM edilsin mi?", parent=self):
            return
        self.link.arm(True)
        self.notice("ARM komutu gönderildi")

    def arm_off(self):
        if not self.link.snapshot()["link"]:
            self.notice("Cihaz bağlı değil", 5)
            return
        if messagebox.askyesno("DISARM", "Motorlar durdurulsun (DISARM) mu?", parent=self):
            self.link.arm(False)
            self.notice("DISARM komutu gönderildi")

    def land_now(self):
        if not self.link.snapshot()["link"]:
            self.notice("Cihaz bağlı değil", 5)
            return
        if messagebox.askyesno("İNİŞ", "LAND (iniş) komutu gönderilsin mi?", parent=self):
            self.link.land()
            self.notice("LAND komutu gönderildi")

    def do_takeoff(self):
        if not self.link.snapshot()["link"]:
            self.notice("Takeoff için cihaz bağlı değil", 5)
            return
        self.link.set_mode("GUIDED")
        self.after(200, lambda: self.link.takeoff(self.num("takeoff", 80)))

    def apply_failsafe(self):
        if not self.link.snapshot()["link"]:
            self.notice("Cihaz bağlı değil", 5)
            return
        alt = self.num("rtl_alt", 100)
        self.link.set_param("FS_LONG_ACTN", FS_ACT[self.v["fs"].get()])
        self.link.set_param("FS_GCS_ENABL", 1)
        self.link.set_param("RTL_ALTITUDE", alt)
        self.link.set_param("ALT_HOLD_RTL", alt * 100)
        self.link.set_param("BATT_FS_LOW_ACT", 2)       # dusuk pil -> RTL
        self.notice("Failsafe parametreleri gönderildi")

    def upload_fence(self):
        if not self.link.snapshot()["link"]:
            self.notice("Cihaz bağlı değil", 5)
            return
        if len(self.fence) < 3 and not messagebox.askyesno(
                "Geofence", "Haritada çizilmiş geofence yok.\nSadece irtifa sınırı (FENCE_MINALT/MAXALT) yazılsın mı?",
                parent=self):
            return
        if not messagebox.askyesno(
                "Geofence", "FENCE parametreleri cihaza yazılsın mı?\n\nFENCE_ENABLE=1\nFENCE_ACTION=1 (RTL)\n"
                            f"FENCE_MINALT={self.num('gf_min', 15):g} m\nFENCE_MAXALT={self.num('gf_max', 120):g} m\n\n"
                            "Not: çokgen geofence yalnızca arayüzde denetlenir; irtifa sınırı otopilot tarafından uygulanır.",
                parent=self):
            return
        self.link.set_param("FENCE_ENABLE", 1)
        self.link.set_param("FENCE_ACTION", 1)
        self.link.set_param("FENCE_MINALT", self.num("gf_min", 15))
        self.link.set_param("FENCE_MAXALT", self.num("gf_max", 120))
        self.notice("Geofence parametreleri gönderildi")

    def fetch_target(self):
        def work():
            try:
                url = f"http://{self.v['server'].get().strip()}/kamikaze"
                with urllib.request.urlopen(url, timeout=2.5) as resp:
                    data = json.loads(resp.read().decode())
                la, lo = float(data["lat"]), float(data["lon"])
                self.ui(lambda: (self.v["lat"].set(str(la)), self.v["lon"].set(str(lo)),
                                 self.notice("Hedef sunucudan alındı")))
            except Exception as e:                      # noqa: BLE001
                self.ui(lambda: self.notice(f"Hedef alınamadı: {e}"))
        threading.Thread(target=work, daemon=True).start()

    def start_kamikaze(self):
        s = self.link.snapshot()
        if not s["link"]:
            self.notice("Kamikaze için cihaz bağlı değil", 5)
            return
        if not s["armed"]:
            self.notice("Kamikaze için araç ARMED olmalı", 5)
            return
        la, lo, al = self.num("lat"), self.num("lon"), self.num("kalt", 5)
        if messagebox.askyesno("Kamikaze Onayı",
                               f"Hedefe dalış/yaklaşma başlatılsın mı?\nLat: {la:.6f}, Lon: {lo:.6f}, İrt: {al} m",
                               parent=self):
            self.link.set_mode("GUIDED")
            self.after(150, lambda: self.link.goto(la, lo, al))
            self.notice(f"Kamikaze: {la:.5f}, {lo:.5f}")

    def abort_mission(self):
        self.link.set_mode("RTL")
        self.notice("Görev iptal edildi -> RTL")

    def _ping_loop(self):
        while True:
            raw = self._server_str            # thread-guvenli kopya (StringVar'a dokunmuyoruz)
            host, port = (raw.split(":", 1) + ["5000"])[:2]
            try:
                t0 = time.perf_counter()
                with socket.create_connection((host, int(port)), timeout=1.5):
                    self.ping = (time.perf_counter() - t0) * 1000.0
            except Exception:                           # noqa: BLE001
                self.ping = None
            time.sleep(2.0)

    # ------------------------------------------------------------------ harita islemleri
    def on_left_click(self, coords):
        lat, lon = coords
        if self.fence_mode:
            self.fence.append((lat, lon))
            self.draw_fence()
            self.notice(f"Geofence noktası eklendi ({len(self.fence)})")

    def draw_route(self):
        for m in self.wp_markers:
            m.delete()
        self.wp_markers.clear()
        if self.wp_path:
            self.wp_path.delete()
            self.wp_path = None
        pts = []
        for i, w in enumerate(self.wps, 1):
            la, lo = (w["lat"], w["lon"]) if isinstance(w, dict) else (w[0], w[1])
            lbl = w.get("label", "WP") if isinstance(w, dict) else "WP"
            pts.append((la, lo))
            self.wp_markers.append(self.map.set_marker(la, lo, text=f"{lbl}{i}"))
        if len(pts) >= 2:
            self.wp_path = self.map.set_path(pts, color="#38bdf8", width=2)

    def clear_route(self):
        self.wps.clear()
        self.draw_route()

    # ------------------------------------------------------------------ ucus izi (trail)
    def update_trail(self, lat, lon, armed):
        """IHA'nin gercek ucus yolunu Mission Planner benzeri cizgi olarak haritaya ekler.
        ARMED iken kirmizi, DISARMED iken gri; durum degisince yeni segment baslar."""
        armed = bool(armed)
        if self.trail_last is not None:
            step = dist_m(self.trail_last[0], self.trail_last[1], lat, lon)
            if step < TRAIL_MIN_STEP_M:
                return
            if step > TRAIL_TELEPORT_M:              # oturum atlamasi: cizgiyi birlestirme
                self._new_trail_segment()
        if self.trail_seg_armed is not None and armed != self.trail_seg_armed:
            self._new_trail_segment()                # ARM/DISARM degisti: yeni segment
        self.trail_seg_armed = armed
        self.trail_pts.append((lat, lon))
        if self.trail_path is None:
            if len(self.trail_pts) >= 2:             # tek noktadan cizgi olmaz
                self.trail_path = self.map.set_path(self.trail_pts, color=TRAIL_COLORS[armed], width=3)
                self.trail_paths.append(self.trail_path)
        else:
            self.trail_path.add_position(lat, lon)
            self.trail_path.draw()                   # add_position cizimi tetiklemiyor
        self.trail_last = (lat, lon)
        if len(self.trail_pts) > TRAIL_MAX_PTS:      # eski yariyi at, kalanla devam et
            self.trail_pts = self.trail_pts[-TRAIL_MAX_PTS // 2:]
            self._redraw_trail_segment(armed)

    def _new_trail_segment(self):
        """Aktif segmenti kapatir; eski cizgi haritada kalir (temizlik icin trail_paths'te)."""
        self.trail_pts, self.trail_path = [], None

    def _redraw_trail_segment(self, armed):
        if self.trail_path is not None:
            if self.trail_path in self.trail_paths:
                self.trail_paths.remove(self.trail_path)
            self.trail_path.delete()
            self.trail_path = None
        if len(self.trail_pts) >= 2:
            self.trail_path = self.map.set_path(self.trail_pts, color=TRAIL_COLORS[armed], width=3)
            self.trail_paths.append(self.trail_path)

    def clear_trail(self):
        """Haritadaki tum ucus izlerini ve toplanan noktalari siler."""
        for p in self.trail_paths:
            try:
                p.delete()
            except Exception:                       # noqa: BLE001
                pass
        self.trail_paths, self.trail_pts, self.trail_path = [], [], None
        self.trail_seg_armed, self.trail_last = None, None
        self.notice("Uçuş izi temizlendi")

    def upload_route(self):
        if not self.wps:
            self.notice("Yüklenecek waypoint yok")
            return
        if not self.link.snapshot()["link"]:
            self.notice("Cihaz bağlı değil", 5)
            return
        self.link.upload_mission(self.wps, self.num("takeoff", 80))

    def draw_fence(self):
        if self.fence_path:
            self.fence_path.delete()
            self.fence_path = None
        if len(self.fence) >= 3:
            self.fence_path = self.map.set_polygon(self.fence, outline_color="#f59e0b", fill_color=None, border_width=2)

    def toggle_fence(self):
        self.fence_mode = not self.fence_mode
        if self.fence_mode and len(self.fence) >= 3:
            self.fence.clear()
            self.draw_fence()
        self.b_fence.configure(text="Çizimi bitir" if self.fence_mode else "Geofence çiz",
                               bg=AMB if self.fence_mode else "#1f2430")

    def focus_uav(self):
        s = self.link.snapshot()
        if s["lat"] is not None:
            self.map.set_position(s["lat"], s["lon"])
            self.follow_done = True

    def toggle_tiles(self):
        self.tiles = "Uydu" if self.tiles == "Harita" else "Harita"
        self.map.set_tile_server(TILES[self.tiles])

    def toggle_offline(self):
        self.offline = not self.offline
        try:
            self.map.use_database_only = self.offline       # yalnizca onbellekteki karolar
            self.b_offline.configure(text="Offline: Açık" if self.offline else "Offline harita",
                                     bg=AMB if self.offline else "#1f2430")
            self.notice("Offline mod: yalnızca önbellekteki karolar kullanılır" if self.offline
                        else "Offline mod kapatıldı")
        except Exception as e:                              # noqa: BLE001
            self.offline = False
            self.log_err(f"Offline mod desteklenmiyor: {e}")
            self.notice("Bu tkintermapview sürümü offline modu desteklemiyor", 6)

    def show_log(self):
        win = tk.Toplevel(self)
        win.title("Günlük · MAVLink + arayüz hataları")
        win.geometry("640x400")
        win.configure(bg=BG)
        t = tk.Text(win, bg=PANEL, fg=TXT, font=FS)
        t.pack(fill="both", expand=True, padx=8, pady=8)
        items = [(ts, f"[{sev}] {txt}") for ts, sev, txt in self.link.messages]
        items += [(ts, f"[UI] {txt}") for ts, txt in self.err_log]
        for ts, txt in sorted(items):
            t.insert("end", f"{time.strftime('%H:%M:%S', time.localtime(ts))}  {txt}\n")
        t.see("end")

    # ------------------------------------------------------------------ kamera
    def toggle_rec(self):
        on = self.cam.toggle_rec()
        self.b_rec.configure(fg=REDC if on else TXT)

    def toggle_cam_size(self):
        self.cam_idx = 1 - self.cam_idx

    def swap_cam_map(self):
        self.cam_main = not self.cam_main
        if self.cam_main:
            self.cam_box.place_forget()
            self.cam_box.place(relx=0, rely=0, relwidth=1, relheight=1)
            self.map.place_forget()
            self.map.place(relx=1.0, x=-10, y=10, anchor="ne", width=360, height=220)
            self.map.lift()
        else:
            self.map.place_forget()
            self.map.place(relx=0, rely=0, relwidth=1, relheight=1)
            self.cam_box.place_forget()
            self.cam_box.place(relx=1.0, x=-10, y=10, anchor="ne")
            self.cam_box.lift()

    def toggle_cam(self):
        if self.cam_on:
            self.cam.stop()
            self.cam_on = False
            self.b_cam.configure(text="Kamera bağla", bg="#1f2430")
            self.notice("Kamera kesildi")
        else:
            src = self.v["cam"].get().strip()
            self.cam.start(src)
            self.cam_on = True
            self.b_cam.configure(text="Kamera kes", bg="#7f1d1d")
            self.notice(f"Kamera açılıyor: {src}")

    def snapshot(self):
        p = self.cam.snapshot()
        self.notice(f"Kare kaydedildi: kayitlar/{os.path.basename(p)}" if p else "Kare yok (kamera kapalı)", 5)

    def cam_tick(self):
        try:
            cam, info = self.cam, dict(self.hud)
            info.update(fps=cam.fps, lock=cam.lock_s, det=cam.det, res=cam.res, rec=cam.rec, cam_err=cam.error)
            self.cam_photo = ImageTk.PhotoImage(render_hud(cam.get_image(), CAM_SIZES[self.cam_idx], info))
            self.cam_label.configure(image=self.cam_photo)
        except Exception as e:                          # noqa: BLE001
            self.log_err(f"cam_tick: {e}")
        self.after(70, self.cam_tick)

    # ------------------------------------------------------------------ alarm + telemetri kaydi
    def _alarm(self, kind, pattern, min_gap=5.0):
        """Sesli uyari: ayni tur icin min_gap saniyede bir calar (UI bloklamaz)."""
        now = time.time()
        if now - self._alarm_t.get(kind, 0.0) < min_gap:
            return
        self._alarm_t[kind] = now
        if winsound is None:
            return

        def beep():
            try:
                for freq, dur in pattern:
                    winsound.Beep(freq, dur)
            except Exception:                           # noqa: BLE001
                pass

        threading.Thread(target=beep, daemon=True).start()

    def log_telemetry(self, s):
        """Saniyede 1 satir CSV: kayitlar/telemetri_*.csv (ucus sonrasi analiz icin)."""
        if not s.get("link"):
            return
        now = time.time()
        if now - self._log_t < 1.0:
            return
        self._log_t = now
        try:
            os.makedirs(KAYIT_DIR, exist_ok=True)
            if self._log_path is None:
                self._log_path = os.path.join(KAYIT_DIR, time.strftime("telemetri_%Y%m%d_%H%M%S.csv"))
                with open(self._log_path, "w", encoding="utf-8") as fh:
                    fh.write("zaman,lat,lon,alt_rel,climb,hdg,roll,pitch,gs,thr,batt,volt,current,mode,armed,fix,sats,hdop\n")
            row = "{:.1f},{},{},{:.1f},{:.2f},{:.1f},{:.1f},{:.1f},{:.1f},{},{},{:.2f},{},{},{},{},{},{:.1f}\n".format(
                now, s.get("lat") or "", s.get("lon") or "", s.get("alt_rel") or 0.0, s.get("climb") or 0.0,
                s.get("hdg") or 0.0, s.get("roll") or 0.0, s.get("pitch") or 0.0, s.get("gs") or 0.0,
                s.get("throttle") or 0, s.get("batt") if s.get("batt") is not None else "",
                s.get("volt") or 0.0, s.get("current") if s.get("current") is not None else "",
                s.get("mode") or "", int(bool(s.get("armed"))), s.get("fix") or 0, s.get("sats") or 0,
                s.get("hdop") or 0.0)
            with open(self._log_path, "a", encoding="utf-8") as fh:
                fh.write(row)
        except Exception as e:                          # noqa: BLE001
            self.log_err(f"Telemetri kaydı hatası: {e}")

    # ------------------------------------------------------------------ ana dongu (5 Hz)
    @staticmethod
    def _enable(w, ok):
        st = "normal" if ok else "disabled"
        try:
            if str(w.cget("state")) != st:
                w.configure(state=st)
        except Exception:                               # noqa: BLE001
            pass

    def tick(self):
        try:
            self._tick()
        except Exception as e:                          # noqa: BLE001
            self.log_err(f"tick: {e}")
        self.after(200, self.tick)

    def _tick(self):
        while not self.q.empty():
            self.q.get_nowait()()
        s = self.link.snapshot()
        link_ok = s["link"]

        # --- durum chip'leri
        self.chips["Sunucu"].configure(text="● Sunucu", fg=GREEN if self.ping is not None else REDC)
        self.chips["Cihaz"].configure(text="● Cihaz", fg=GREEN if link_ok else REDC)
        fix_name = FIX_NAMES.get(s["fix"], "-")
        self.chips["GPS"].configure(text=f"GPS {fix_name} · {s['sats']}",
                                    fg=GREEN if (link_ok and s["fix"] >= 3) else (AMB if link_ok else REDC))
        self.chips["Mod"].configure(text=s["mode"])
        self.chips["ARM"].configure(text="ARMED" if s["armed"] else "DISARMED", fg=AMB if s["armed"] else TXT)
        self.chips["Pil"].configure(text=f"Pil {s['batt']}%" if s["batt"] is not None else "Pil -")
        self.chips["Volt"].configure(text=f"{s['volt']:.1f} V" if s["volt"] else "Volt -")

        # --- baglantiya gore buton kilidi
        for w in (self.b_arm, self.b_disarm, self.b_land, self.b_takeoff, self.b_rtl, self.b_loiter,
                  self.b_fence_up, self.b_failsafe):
            self._enable(w, link_ok)

        # --- otomatik yeniden baglanma (heartbeat 3 sn'den uzun sure gelmezse)
        if self.want_link and self.auto_reconn.get() and self.link.running and not link_ok:
            now = time.time()
            if now - self._reconn_t > 5.0 and self._reconn_tries < 12:
                self._reconn_t, self._reconn_tries = now, self._reconn_tries + 1
                self.notice(f"Yeniden bağlanma denemesi {self._reconn_tries}/12...", 4)
                self._reconnect()
        if link_ok:
            if not self._was_linked:
                self._log_path = None                   # her ucus oturumu icin yeni CSV
            self._reconn_tries = 0
        self._was_linked = link_ok

        # --- STATUSTEXT -> banner (otopilot uyarilari gorunur olsun)
        msgs = self.link.messages
        if len(msgs) > self._last_status_idx:
            for _ts, sev, txt in msgs[self._last_status_idx:]:
                if sev <= 4:                            # EMERGENCY..WARNING
                    self.notice(f"UAV: {txt}", 8)
            self._last_status_idx = len(msgs)

        self.stats["HIZ"].configure(text=f"HIZ {s['gs']:.0f} m/s")
        self.stats["İRT"].configure(text=f"İRT {s['alt_rel']:.0f} m")
        self.stats["WP"].configure(text=f"WP {s['wp_seq']}/{s['wp_total']} · {s['wp_dist']:.0f} m")
        n_msgs = len(self.link.messages) + len(self.err_log)
        self.b_msg.configure(text=f"Günlük ({n_msgs})")
        if link_ok and self.cb_mode["values"] != tuple(self.link.mode_names()):
            self.cb_mode.configure(values=self.link.mode_names())

        gf, gf_warn, inside = None, False, True
        home_dist = home_brg = None
        if s["lat"] is not None:
            if abs(s["hdg"] - self.uav_hdg) >= 3 or not self.uav_marker:
                self.uav_hdg, self.uav_icon = s["hdg"], uav_icon(s["hdg"])
                if self.uav_marker:
                    self.uav_marker.change_icon(self.uav_icon)
            if not self.uav_marker:
                self.uav_marker = self.map.set_marker(s["lat"], s["lon"], icon=self.uav_icon)
            self.uav_marker.set_position(s["lat"], s["lon"])
            self.update_trail(s["lat"], s["lon"], s["armed"])
            if not self.follow_done:
                self.map.set_position(s["lat"], s["lon"])
                self.follow_done = True
            gf, inside = dist_to_polygon_m(s["lat"], s["lon"], self.fence)
            gf_warn = gf is not None and (not inside or gf <= self.num("gf_warn", 50))
            if s.get("home_lat") is not None:
                if self.home_marker is None:
                    self.home_marker = self.map.set_marker(s["home_lat"], s["home_lon"], text="EV")
                home_dist = dist_m(s["lat"], s["lon"], s["home_lat"], s["home_lon"])
                home_brg = bearing_deg(s["lat"], s["lon"], s["home_lat"], s["home_lon"])

        # --- sesli alarmlar
        if self.link.running and not link_ok:
            self._alarm("link", [(880, 150), (660, 250)])
        if s["armed"] and s["batt"] is not None and s["batt"] < 15:
            self._alarm("batt", [(1200, 120), (1200, 120), (1200, 120)])
        if gf is not None and not inside:
            self._alarm("gf", [(1500, 120), (1000, 120), (1500, 120)])

        # --- banner (en onemli uyari)
        alert = None
        if not link_ok and self.link.running:
            alert = ("HATA  Cihazdan heartbeat gelmiyor", RED)
        elif gf is not None and not inside:
            alert = ("HATA  Geofence dışında!", RED)
        elif gf_warn:
            alert = (f"UYARI  Geofence sınırına {gf:.0f} m kaldı", AMBER)
        elif self.ping is not None and self.ping > 300:
            alert = (f"HATA  Sunucu bağlantısı zayıf (ping {self.ping:.0f} ms)", RED)
        elif time.time() < self.notice_until:
            alert = (self.notice_txt, AMBER)
        if alert:
            red = alert[1] == RED
            self.banner.configure(text=alert[0], bg="#5a1414" if red else "#5a3e08",
                                  fg="#ffe3e0" if red else "#ffe9b8", highlightbackground="#f85149")
            self.banner.place(relx=0.5, x=-(CAM_SIZES[self.cam_idx][0] + 20) // 2 + 20, y=10, anchor="n")
        else:
            self.banner.place_forget()

        # --- pil RTL esigi (arayuz tarafi guvenlik agi)
        thr = self.num("batt", 25)
        if s["armed"] and s["batt"] is not None and s["batt"] <= thr and not self.batt_rtl_done and s["mode"] != "RTL":
            self.batt_rtl_done = True
            self.link.set_mode("RTL")
            self.notice(f"Pil %{s['batt']} ≤ %{thr:.0f}: RTL")
        elif s["batt"] is not None and s["batt"] > thr + 5:
            self.batt_rtl_done = False

        # --- HUD bilgisi (kamera uzerine cizilir)
        cells = max(1, int(round((s["volt"] or 0.0) / 3.7))) if s.get("volt") else None
        self.hud = dict(gs=s["gs"], alt=s["alt_rel"], mode=s["mode"], armed=s["armed"], batt=s["batt"], gf=gf,
                        gf_warn=gf_warn, alert=alert, link=link_ok,
                        roll=s.get("roll", 0.0), pitch=s.get("pitch", 0.0), thr=s.get("throttle", 0),
                        vsi=s.get("climb", 0.0), volt=s.get("volt"), cells=cells,
                        home_dist=home_dist, home_brg=home_brg, fix=fix_name, sats=s["sats"])
        self.log_telemetry(s)

        if self.cur == "Testler":
            self.update_test()
        elif self.cur == "Parametreler":
            n, tot = self.params_tab.tick_status()
            if n != self._pcount and (n == tot or n < self._pcount or n - self._pcount >= 100):
                self._pcount = n
                self.params_tab.refresh()

    def on_close(self):
        self.save_cfg()
        self.cam.stop()
        self.link.disconnect()
        self.destroy()


if __name__ == "__main__":
    App().mainloop()
