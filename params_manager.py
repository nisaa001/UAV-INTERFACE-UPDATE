"""Mission Planner benzeri parametre yonetimi: grup filtresi, aciklamalar, duzenleme ve .param dosyasi islemleri.
Arayuzde cihaz bagli olmasa bile varsayilan Mission Planner / ArduPlane parametreleri listelenir.
"""
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk

# (Varsayilan Deger, Birim, Grup, Mission Planner Aciklamasi)
DEFAULT_PARAMS = {
    # Failsafe / RTL
    "FS_LONG_ACTN": (1.0, "-", "Failsafe / RTL", "Uzun GCS/RC kopmasinda aksiyon (0:Devam, 1:RTL, 2:Glide)"),
    "FS_LONG_TIMEOUT": (5.0, "s", "Failsafe / RTL", "Uzun failsafe tetiklenme suresi (saniye)"),
    "FS_SHORT_ACTN": (0.0, "-", "Failsafe / RTL", "Kisa failsafe aksiyonu (0:CIRCLE/FBWA, 1:FBWA, 3:Devre disi)"),
    "FS_SHORT_TIMEOUT": (1.5, "s", "Failsafe / RTL", "Kisa failsafe tetiklenme suresi (saniye)"),
    "FS_GCS_ENABL": (1.0, "-", "Failsafe / RTL", "GCS heartbeat kaybi failsafe etkinlestirme (0:Kapali, 1:Acik)"),
    "RTL_ALTITUDE": (100.0, "m", "Failsafe / RTL", "Eve donus (RTL) hedef irtifasi (metre)"),
    "ALT_HOLD_RTL": (10000.0, "cm", "Failsafe / RTL", "Eski surum RTL hedef irtifasi (santimetre)"),
    "RTL_AUTOLAND": (0.0, "-", "Failsafe / RTL", "RTL sonrasi otomatik inis davranisi"),
    "BATT_LOW_VOLT": (10.5, "V", "Failsafe / RTL", "Dusuk pil voltaj uyari/failsafe esigi"),
    "BATT_CRT_VOLT": (9.9, "V", "Failsafe / RTL", "Kritik pil voltaj failsafe esigi"),
    "BATT_LOW_MAH": (0.0, "mAh", "Failsafe / RTL", "Kalan kapasite dusuk pil esigi"),
    "BATT_FS_LOW_ACT": (2.0, "-", "Failsafe / RTL", "Dusuk pil aksiyonu (0:Yok, 1:Land, 2:RTL)"),
    "FENCE_ENABLE": (0.0, "-", "Failsafe / RTL", "Cografik sinir (Geofence) etkin (0:Kapali, 1:Acik)"),
    "FENCE_ACTION": (1.0, "-", "Failsafe / RTL", "Geofence ihlal aksiyonu (1:RTL/Guided, 2:Raporla)"),
    "FENCE_MAXALT": (150.0, "m", "Failsafe / RTL", "Geofence maksimum irtifa siniri"),
    "FENCE_MINALT": (15.0, "m", "Failsafe / RTL", "Geofence minimum irtifa siniri"),

    # Ucus / AHRS / Navigasyon
    "AIRSPEED_CRUISE": (15.0, "m/s", "Uçuş / AHRS", "Otonom ucuslarda hedeflenen seyir hava hizi"),
    "AIRSPEED_MIN": (11.0, "m/s", "Uçuş / AHRS", "Minimum guvenli hava hizi (stall korumasi)"),
    "AIRSPEED_MAX": (25.0, "m/s", "Uçuş / AHRS", "Maksimum izin verilen hava hizi"),
    "LIM_ROLL_CD": (4500.0, "cdeg", "Uçuş / AHRS", "Maksimum yatıs (roll) acisi (4500 = 45 derece)"),
    "LIM_PITCH_MAX": (2000.0, "cdeg", "Uçuş / AHRS", "Maksimum tirmanis (pitch) acisi"),
    "LIM_PITCH_MIN": (-2500.0, "cdeg", "Uçuş / AHRS", "Maksimum dalis (pitch) acisi"),
    "WP_RADIUS": (30.0, "m", "Uçuş / AHRS", "Waypoint gecis kabul yaricapi"),
    "WP_LOITER_RAD": (60.0, "m", "Uçuş / AHRS", "Loiter (daire cizme) yaricapi"),
    "TKOFF_THR_MINSPD": (4.0, "m/s", "Uçuş / AHRS", "Otomatik kalkis icin minimum yer hizi"),
    "TKOFF_ALT": (50.0, "m", "Uçuş / AHRS", "Otomatik kalkis hedef irtifasi"),
    "AHRS_ORIENTATION": (0.0, "-", "Uçuş / AHRS", "Otopilot kartinin ucak uzerindeki montaj yonu"),
    "COMPASS_USE": (1.0, "-", "Uçuş / AHRS", "Birincil pusula sensoru kullanimi (0:Kapali, 1:Acik)"),
    "ARMING_CHECK": (1.0, "-", "Uçuş / AHRS", "ARM oncesi guvenlik kontrolleri bit maskesi (1:Tumu)"),
    "GPS_TYPE": (1.0, "-", "Uçuş / AHRS", "Birincil GPS alici protokolu (1:AUTO)"),

    # PID / Kontrol
    "RLL2SRV_P": (0.4, "-", "PID / Kontrol", "Roll ekseni oransal (P) kazanci"),
    "RLL2SRV_I": (0.04, "-", "PID / Kontrol", "Roll ekseni integral (I) kazanci"),
    "RLL2SRV_D": (0.02, "-", "PID / Kontrol", "Roll ekseni turev (D) kazanci"),
    "PTCH2SRV_P": (0.4, "-", "PID / Kontrol", "Pitch ekseni oransal (P) kazanci"),
    "PTCH2SRV_I": (0.04, "-", "PID / Kontrol", "Pitch ekseni integral (I) kazanci"),
    "PTCH2SRV_D": (0.02, "-", "PID / Kontrol", "Pitch ekseni turev (D) kazanci"),
    "NAVL1_PERIOD": (20.0, "s", "PID / Kontrol", "L1 navigasyon takip periyodu (dusuk = daha keskin donus)"),
    "TECS_SINK_MAX": (5.0, "m/s", "PID / Kontrol", "Maksimum alcalma hizi"),
    "TECS_CLMB_MAX": (5.0, "m/s", "PID / Kontrol", "Maksimum tirmanma hizi"),

    # Servo / RC
    "SERVO1_FUNCTION": (4.0, "-", "Servo / RC", "Kanal 1 fonksiyonu (4:Aileron)"),
    "SERVO1_MIN": (1100.0, "us", "Servo / RC", "Kanal 1 minimum PWM darbe genisligi"),
    "SERVO1_TRIM": (1500.0, "us", "Servo / RC", "Kanal 1 merkez (trim) PWM degeri"),
    "SERVO1_MAX": (1900.0, "us", "Servo / RC", "Kanal 1 maksimum PWM darbe genisligi"),
    "SERVO2_FUNCTION": (19.0, "-", "Servo / RC", "Kanal 2 fonksiyonu (19:Elevator)"),
    "SERVO3_FUNCTION": (70.0, "-", "Servo / RC", "Kanal 3 fonksiyonu (70:Throttle/Motor)"),
    "SERVO4_FUNCTION": (21.0, "-", "Servo / RC", "Kanal 4 fonksiyonu (21:Rudder)"),
    "THR_MIN": (0.0, "%", "Servo / RC", "Minimum gaz yuzdesi"),
    "THR_MAX": (100.0, "%", "Servo / RC", "Maksimum gaz yuzdesi"),
    "THR_FAILSAFE": (1.0, "-", "Servo / RC", "RC gaz failsafe etkin (0:Kapali, 1:Acik)"),
    "RC_SPEED": (50.0, "Hz", "Servo / RC", "Servo/ESC PWM yenileme frekansi"),
}

GROUPS = ["Tümü", "Failsafe / RTL", "Uçuş / AHRS", "PID / Kontrol", "Servo / RC", "Diğer"]


def get_param_meta(name: str):
    """(varsayilan_deger, birim, grup, aciklama) dondurur."""
    if name in DEFAULT_PARAMS:
        return DEFAULT_PARAMS[name]
    up = name.upper()
    if up.startswith(("FS_", "RTL_", "BATT_", "FENCE_")):
        grp = "Failsafe / RTL"
    elif up.startswith(("RLL", "PTCH", "YAW", "NAVL1", "TECS_", "PID", "ATC_")):
        grp = "PID / Kontrol"
    elif up.startswith(("AHRS_", "INS_", "COMPASS_", "GPS_", "BARO_", "WP_", "NAV_", "ARSPD_", "AIRSPEED_", "LIM_", "TKOFF_", "ARMING_")):
        grp = "Uçuş / AHRS"
    elif up.startswith(("SERVO", "RC", "MOT_", "THR_")):
        grp = "Servo / RC"
    else:
        grp = "Diğer"
    return (None, "-", grp, "Cihazdan okunan ArduPilot parametresi")


class ParamsTab:
    """Mission Planner Full Parameter List benzeri arayuz sekmesi."""

    def __init__(self, parent, link, notice_fn, colors, fonts):
        self.parent = parent
        self.link = link
        self.notice = notice_fn
        self.c = colors
        self.f = fonts
        self.edits = {}
        self.only_changed = False
        self.group_var = tk.StringVar(value="Tümü")
        self.search_var = tk.StringVar()
        self.frame = self._build()
        self.refresh()

    def _btn(self, master, text, cmd, kind="n"):
        bg = {"n": "#1f2430", "p": self.c["BLUE"], "d": "#7f1d1d"}[kind]
        return tk.Button(
            master, text=text, command=cmd, bg=bg, fg=self.c["TXT"],
            activebackground=bg, activeforeground=self.c["TXT"], relief="flat", bd=0,
            padx=10, pady=6, font=self.f["F"], cursor="hand2",
            highlightthickness=1, highlightbackground=self.c["BORDER"]
        )

    def _build(self):
        p = tk.Frame(self.parent, bg=self.c["BG"])

        top = tk.Frame(p, bg=self.c["BG"])
        top.pack(fill="x", padx=10, pady=(10, 6))

        tk.Label(top, text="Grup:", bg=self.c["BG"], fg=self.c["MUTED"], font=self.f["FS"]).pack(side="left", padx=(0, 4))
        cb = ttk.Combobox(top, textvariable=self.group_var, values=GROUPS, state="readonly", width=16, font=self.f["F"])
        cb.pack(side="left", padx=(0, 8))
        cb.bind("<<ComboboxSelected>>", lambda _e: self.refresh())

        tk.Label(top, text="Ara:", bg=self.c["BG"], fg=self.c["MUTED"], font=self.f["FS"]).pack(side="left", padx=(0, 4))
        e = ttk.Entry(top, textvariable=self.search_var, font=self.f["F"])
        e.pack(side="left", fill="x", expand=True, ipady=4)
        e.bind("<KeyRelease>", lambda _e: self.refresh())

        self.b_chg = self._btn(top, "Değişenler (0)", lambda: self.toggle_changed(True))
        self.b_chg.pack(side="left", padx=6)
        self._btn(top, "Tümü", lambda: self.toggle_changed(False)).pack(side="left")

        fr = tk.Frame(p, bg=self.c["PANEL"], highlightbackground=self.c["BORDER"], highlightthickness=1)
        fr.pack(fill="both", expand=True, padx=10)

        cols = ("n", "v", "d", "def", "unit", "g", "desc")
        self.tree = ttk.Treeview(fr, columns=cols, show="headings")
        headers = [
            ("n", "Parametre", 185),
            ("v", "Değer", 105),
            ("d", "Cihazda", 105),
            ("def", "Varsayılan", 100),
            ("unit", "Birim", 65),
            ("g", "Grup", 130),
            ("desc", "Açıklama (Mission Planner)", 430),
        ]
        for cid, title, w in headers:
            self.tree.heading(cid, text=title, command=lambda col=cid: self._sort_col(col))
            self.tree.column(cid, width=w, anchor="w" if cid in ("n", "g", "desc") else "center")

        self.tree.tag_configure("chg", foreground=self.c["AMB"])
        self.tree.tag_configure("live", foreground=self.c["TXT"])
        self.tree.tag_configure("preset", foreground="#b6c0d2")

        sb = ttk.Scrollbar(fr, command=self.tree.yview)
        self.tree.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.tree.pack(fill="both", expand=True)
        self.tree.bind("<Double-1>", self.edit_selected)
        self.tree.bind("<Return>", self.edit_selected)

        bot = tk.Frame(p, bg=self.c["BG"])
        bot.pack(fill="x", padx=10, pady=10)
        for text, fn, kind in (
            ("Cihazdan Oku", self.read_from_uav, "n"),
            ("Değişenleri Yaz", self.write_to_uav, "p"),
            ("Seçileni Düzenle", self.edit_selected, "n"),
            ("Varsayılana Sıfırla", self.reset_selected_to_default, "n"),
            ("Değişiklikleri Geri Al", self.revert_edits, "n"),
            (".param Yükle", self.load_file, "n"),
            (".param Kaydet", self.save_file, "n"),
        ):
            self._btn(bot, text, fn, kind).pack(side="left", padx=(0, 6))

        self.status_lbl = tk.Label(bot, text="", bg=self.c["BG"], fg=self.c["MUTED"], font=self.f["FS"])
        self.status_lbl.pack(side="left", padx=10)
        return p

    def _sort_col(self, col):
        items = [(self.tree.set(k, col), k) for k in self.tree.get_children("")]
        try:
            items.sort(key=lambda x: float(x[0].replace(",", ".")))
        except ValueError:
            items.sort(key=lambda x: x[0])
        for idx, (_, k) in enumerate(items):
            self.tree.move(k, "", idx)

    def refresh(self):
        q = self.search_var.get().upper().strip()
        grp = self.group_var.get()
        self.tree.delete(*self.tree.get_children())

        all_names = sorted(set(DEFAULT_PARAMS) | set(self.link.params) | set(self.edits))
        shown = 0
        for n in all_names:
            def_val, unit, g, desc = get_param_meta(n)
            if grp != "Tümü" and g != grp:
                continue
            if self.only_changed and n not in self.edits:
                continue
            if q and q not in n.upper() and q not in desc.upper() and q not in g.upper():
                continue

            dev = self.link.params.get(n)
            cur = self.edits.get(n, dev if dev is not None else def_val)

            cur_s = "-" if cur is None else f"{cur:g}"
            dev_s = "-" if dev is None else f"{dev:g}"
            def_s = "-" if def_val is None else f"{def_val:g}"

            if n in self.edits:
                tag = ("chg",)
            elif dev is not None:
                tag = ("live",)
            else:
                tag = ("preset",)

            self.tree.insert("", "end", iid=n, tags=tag, values=(n, cur_s, dev_s, def_s, unit, g, desc))
            shown += 1

        self.b_chg.configure(text=f"Değişenler ({len(self.edits)})")
        if not self.link.param_count:
            self.status_lbl.configure(text=f"Gösterilen: {shown} parametre (Cihaz bağlı değil — önizleme/düzenleme aktif)")

    def toggle_changed(self, on=True):
        self.only_changed = on
        self.refresh()

    def edit_selected(self, _e=None):
        n = self.tree.focus()
        if not n:
            return
        def_val, unit, _g, desc = get_param_meta(n)
        def_hint = f"\nVarsayılan: {def_val:g} {unit}" if def_val is not None else ""
        raw = simpledialog.askstring(
            "Parametre Düzenle",
            f"{n}\n{desc}{def_hint}\n\nYeni değer girin:",
            initialvalue=self.tree.set(n, "v"),
            parent=self.frame.winfo_toplevel(),
        )
        if raw is None or not raw.strip():
            return
        try:
            val = float(raw.strip().replace(",", "."))
        except ValueError:
            messagebox.showwarning("Geçersiz Değer", "Lütfen sayısal bir parametre değeri girin.")
            return
        base_val = self.link.params.get(n, def_val)
        if base_val is not None and abs(val - base_val) < 1e-9:
            self.edits.pop(n, None)
        else:
            self.edits[n] = val
        self.refresh()

    def reset_selected_to_default(self):
        n = self.tree.focus()
        if not n:
            return
        def_val, _u, _g, _d = get_param_meta(n)
        if def_val is None:
            self.notice(f"{n} için tanımlı varsayılan değer yok")
            return
        dev = self.link.params.get(n)
        if dev is not None and abs(dev - def_val) < 1e-9:
            self.edits.pop(n, None)
        else:
            self.edits[n] = def_val
        self.refresh()
        self.notice(f"{n} varsayılan değere ({def_val:g}) ayarlandı")

    def revert_edits(self):
        if not self.edits:
            return
        self.edits.clear()
        self.refresh()
        self.notice("Bekleyen parametre değişiklikleri geri alındı")

    def read_from_uav(self):
        self.edits.clear()
        self.link.request_params()
        self.notice("Cihazdan parametre listesi isteniyor...")

    def write_to_uav(self):
        if not self.edits:
            self.notice("Cihaza yazılacak değişmiş parametre yok")
            return
        items = list(self.edits.items())
        self.edits.clear()
        self.refresh()

        def work():                                    # UI donmasin: yazim arka planda
            for n, v in items:
                self.link.set_param(n, v)
                time.sleep(0.03)
            self.frame.after(0, lambda: self.notice(f"{len(items)} parametre cihaza gönderildi"))

        self.notice(f"{len(items)} parametre cihaza gönderiliyor...")
        threading.Thread(target=work, daemon=True).start()

    def load_file(self):
        path = filedialog.askopenfilename(filetypes=[("Param dosyası", "*.param *.parm *.txt"), ("Hepsi", "*.*")])
        if not path:
            return
        loaded = 0
        with open(path, encoding="utf-8", errors="ignore") as fh:
            for line in fh:
                s = line.strip()
                if not s or s.startswith("#"):
                    continue
                parts = s.replace(",", " ").replace("\t", " ").split()
                if len(parts) < 2:
                    continue
                try:
                    v = float(parts[1])
                except ValueError:
                    continue
                name = parts[0]
                def_val = DEFAULT_PARAMS.get(name, (None,))[0]
                base = self.link.params.get(name, def_val)
                if base is None or abs(base - v) > 1e-9:
                    self.edits[name] = v
                loaded += 1
        self.refresh()
        self.notice(f"{loaded} satır okundu ({len(self.edits)} fark listede)")

    def save_file(self):
        path = filedialog.asksaveasfilename(defaultextension=".param", filetypes=[("Param dosyası", "*.param")])
        if not path:
            return
        all_keys = sorted(set(DEFAULT_PARAMS) | set(self.link.params) | set(self.edits))
        with open(path, "w", encoding="utf-8") as fh:
            fh.write("# Mission Planner uyumlu parametre dosyasi\n")
            for k in all_keys:
                def_val = DEFAULT_PARAMS.get(k, (0.0,))[0]
                val = self.edits.get(k, self.link.params.get(k, def_val if def_val is not None else 0.0))
                fh.write(f"{k},{val:g}\n")
        self.notice("Parametreler .param dosyasına kaydedildi")

    def tick_status(self):
        n, tot = len(self.link.params), self.link.param_count
        if tot:
            self.status_lbl.configure(text=f"Cihazdan okunan: {n}/{tot}")
        return n, tot