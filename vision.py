"""Kamera yakalama + kayit + HUD (onemli bilgiler goruntunun uzerine cizilir).

v2 eklemeleri:
- Kayit, kameranin gercek FPS'i ile ve kayitlar/ klasorune yazilir.
- snapshot(): anlik kareyi JPG olarak kaydeder.
- HUD: kucuk yapay ufuk (roll/pitch), VSI, throttle, voltaj/hucre, ev mesafesi/yonu, GPS fix adi.
"""
import os
import threading
import time

from PIL import Image, ImageDraw, ImageFont

try:
    import cv2
except ImportError:                                   # opencv yoksa kamera devre disi, uygulama yine calisir
    cv2 = None

LOCK_TARGET_S = 4.0
KAYIT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "kayitlar")


class Camera:
    """src: '0' (webcam), 'rtsp://...', 'udp://...' gibi OpenCV'nin acabildigi her kaynak.

    detector: istege bagli fonksiyon  frame_bgr -> (x, y, w, h, guven 0..1) veya None.
    Rakip tespit algoritmanizi buraya baglayin: cam.detector = benim_detektor
    """

    def __init__(self):
        self.detector = None
        self.frame = None
        self.fps, self.res, self.error = 0.0, (0, 0), "Kaynak yok"
        self.det, self.lock_s = None, 0.0
        self.rec, self._writer, self._rec_fps = False, None, 25.0
        self._run, self._mu = False, threading.Lock()

    def start(self, src):
        self.stop()
        if cv2 is None:
            self.error = "opencv-python kurulu degil"
            return
        self._run, self.error = True, "Baglaniyor..."
        threading.Thread(target=self._loop, args=(src.strip(),), daemon=True).start()

    def stop(self):
        self._run = False
        self._close_writer()
        self.frame = None

    def toggle_rec(self):
        self.rec = not self.rec
        if not self.rec:
            self._close_writer()
        return self.rec

    def snapshot(self):
        """Anlik kareyi kayitlar/ klasorune JPG olarak kaydeder; dosya yolunu dondurur (yoksa None)."""
        with self._mu:
            frame = None if self.frame is None else self.frame.copy()
        if frame is None:
            return None
        try:
            os.makedirs(KAYIT_DIR, exist_ok=True)
            path = os.path.join(KAYIT_DIR, time.strftime("kare_%Y%m%d_%H%M%S.jpg"))
            Image.fromarray(frame).save(path, quality=92)
            return path
        except Exception:                                       # noqa: BLE001
            return None

    def _close_writer(self):
        if self._writer is not None:
            self._writer.release()
            self._writer = None

    def _loop(self, src):
        cap = cv2.VideoCapture(int(src) if src.isdigit() else src)
        if not cap.isOpened():
            self.error = "Kamera acilamadi"
            return
        self.error, t_prev = "", time.time()
        is_file = not src.isdigit() and "://" not in src
        cap_fps = cap.get(cv2.CAP_PROP_FPS) or 25.0
        self._rec_fps = max(5.0, min(60.0, float(cap_fps)))
        delay = 1.0 / self._rec_fps if is_file else 0
        while self._run:
            ok, fr = cap.read()
            if not ok:
                self.error = "Goruntu yok"
                time.sleep(0.2)
                continue
            self.error = ""
            if delay:
                time.sleep(delay)
            now = time.time()
            dt, t_prev = now - t_prev, now
            self.fps = 0.9 * self.fps + 0.1 / dt if dt > 0 else self.fps
            h, w = fr.shape[:2]
            self.res = (w, h)
            if self.detector:
                try:
                    self.det = self.detector(fr)
                except Exception:                               # noqa: BLE001
                    self.det = None
            self.lock_s = min(self.lock_s + dt, LOCK_TARGET_S) if self.det else 0.0
            if self.rec:
                if self._writer is None:
                    try:
                        os.makedirs(KAYIT_DIR, exist_ok=True)
                        name = os.path.join(KAYIT_DIR, time.strftime("kayit_%Y%m%d_%H%M%S.mp4"))
                        self._writer = cv2.VideoWriter(name, cv2.VideoWriter_fourcc(*"mp4v"),
                                                       self._rec_fps, (w, h))
                    except Exception:                           # noqa: BLE001
                        self._writer = None
                if self._writer is not None:
                    self._writer.write(fr)
            with self._mu:
                self.frame = cv2.cvtColor(fr, cv2.COLOR_BGR2RGB)
        cap.release()

    def get_image(self):
        with self._mu:
            return None if self.frame is None else Image.fromarray(self.frame)



# --------------------------------------------------------------------------- HUD
def _font(size):
    for name in ("segoeui.ttf", "arial.ttf", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


_F = _font(11)
_FB = _font(15)
GREEN, AMBER, RED, WHITE = (63, 185, 80), (245, 165, 36), (248, 81, 73), (236, 239, 244)
_DIRS = ["↑", "↗", "→", "↘", "↓", "↙", "←", "↖"]


def _chip(d, x, y, text, color=WHITE):
    l, t, r, b = d.textbbox((0, 0), text, font=_F)
    w, h = r - l + 10, 22
    d.rounded_rectangle((x, y, x + w, y + h), 6, fill=(8, 11, 18, 190))
    d.text((x + 5, y + 3 - t), text, font=_F, fill=color + (255,))
    return x + w + 4


def _arm_badge(d, W, info):
    """Sag ust kose: anlik ARMED / DISARMED etiketi (baglanti yoksa gri 'BAGLANTI YOK')."""
    if not info.get("link", True):
        text, col = "BAĞLANTI YOK", (150, 158, 175)
        dot = True
    elif info.get("armed"):
        text, col = "ARMED", RED
        dot = int(time.time() * 2) % 2 == 0          # armed iken nokta yanip soner
    else:
        text, col = "DISARMED", GREEN
        dot = True
    l, t, r, b = d.textbbox((0, 0), text, font=_FB)
    w, h = r - l + 38, 28
    x1 = W - 8
    x0 = x1 - w
    d.rounded_rectangle((x0, 8, x1, 8 + h), 7, fill=(8, 11, 18, 205), outline=col + (255,), width=2)
    if dot:
        d.ellipse((x0 + 10, 8 + h // 2 - 5, x0 + 20, 8 + h // 2 + 5), fill=col + (255,))
    d.text((x0 + 26, 8 + h // 2 - (t + b) // 2 - 1), text, font=_FB, fill=col + (255,))


def _horizon(ov, cx, cy, r, roll_deg, pitch_deg):
    """Kucuk yapay ufuk: roll/pitch'e gore egik gokyuzu-yer cizgisi (daire maske).
    Sonuc, verilen RGBA katmana (ov) yerinde islenir."""
    size = 2 * r + 2
    im = Image.new("RGBA", (size, size), (0, 0, 0, 0))
    hd = ImageDraw.Draw(im)
    hd.rectangle((0, 0, size, size // 2), fill=(28, 58, 105, 210))
    hd.rectangle((0, size // 2, size, size), fill=(74, 52, 22, 210))
    off = max(-r * 0.8, min(r * 0.8, pitch_deg * 1.2))
    hd.line((0, size // 2 + off, size, size // 2 + off), fill=(255, 255, 255, 235), width=2)
    im = im.rotate(-roll_deg, resample=Image.BICUBIC)
    mask = Image.new("L", (size, size), 0)
    ImageDraw.Draw(mask).ellipse((1, 1, size - 2, size - 2), fill=255)
    out = Image.new("RGBA", (size, size), (0, 0, 0, 0))
    out.paste(im, (0, 0), mask)
    od = ImageDraw.Draw(out)
    od.ellipse((1, 1, size - 2, size - 2), outline=(205, 210, 220, 255), width=2)
    od.line((r, r - 8, r, r + 8), fill=(255, 200, 60, 255), width=2)
    od.line((r - 8, r, r + 8, r), fill=(255, 200, 60, 255), width=2)
    ov.alpha_composite(out, (cx - r, cy - r))


def _home_text(info):
    dist = info.get("home_dist")
    if dist is None:
        return None
    brg = info.get("home_brg") or 0.0
    idx = int(((brg + 22.5) % 360) // 45)
    return f"Ev {dist:.0f} m {_DIRS[idx]}"


def render_hud(img, size, info):
    """img: PIL (veya None). info: durum/ucus bilgileri sozlugu. Boyutlandirilmis RGBA->RGB dondurur."""
    W, H = size
    if img is None:
        base = Image.new("RGB", size, (24, 29, 40))
    else:
        base = img.convert("RGB").resize(size)
    ov = Image.new("RGBA", size, (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)

    if img is None:                                   # yer tutucu
        d.text((W // 2, H // 2 - 28), info.get("cam_err") or "KAMERA YOK", font=_font(15), fill=(150, 158, 175, 255),
               anchor="mm")
    # nisan
    cx, cy = W // 2, H // 2
    d.line((cx - 22, cy, cx + 22, cy), fill=(255, 255, 255, 110), width=1)
    d.line((cx, cy - 22, cx, cy + 22), fill=(255, 255, 255, 110), width=1)
    # tespit kutusu
    det = info.get("det")
    if det and info.get("res", (0, 0))[0]:
        sx, sy = W / info["res"][0], H / info["res"][1]
        x, y, w, h = det[:4]
        d.rectangle((x * sx, y * sy, (x + w) * sx, (y + h) * sy), outline=(250, 204, 21, 255), width=2)

    _arm_badge(d, W, info)
    r = 26 if W >= 500 else 20
    _horizon(ov, W - 10 - r, 46 + r, r, info.get("roll", 0.0), info.get("pitch", 0.0))

    # ust satir
    tracking = det is not None
    x = _chip(d, 8, 8, "TRACKING" if tracking else "ARANIYOR", GREEN if tracking else AMBER)
    x = _chip(d, x, 8, f"FPS {info.get('fps', 0):.1f}")
    if info.get("rec"):
        _chip(d, x, 8, "● REC", RED)
    x = _chip(d, 8, 34, f"Kilit {info.get('lock', 0):.1f} / {LOCK_TARGET_S:.1f} s", AMBER)
    if det:
        x = _chip(d, x, 34, f"Rakip %{int(det[4] * 100)}")
    fix_txt = str(info.get("fix", "-"))
    _chip(d, x, 34, f"GPS {fix_txt} · {info.get('sats', 0)}",
          GREEN if fix_txt.startswith(("3", "D", "R")) else AMBER)
    # uyari satiri (en onemli mesaj)
    if info.get("alert"):
        txt, col = info["alert"]
        l, t, r_, b = d.textbbox((0, 0), txt, font=_F)
        bw = min(W - 16, r_ - l + 18)
        d.rounded_rectangle((W // 2 - bw // 2, 62, W // 2 + bw // 2, 84), 6, fill=(90, 20, 20, 215) if col == RED else
                            (95, 62, 8, 215), outline=col + (255,))
        d.text((W // 2, 73), txt, font=_F, fill=(255, 236, 200, 255), anchor="mm")
    # kilitlenme cubugu
    by = H - 70
    d.rounded_rectangle((10, by, W - 10, by + 5), 3, fill=(30, 33, 40, 200))
    frac = min(1.0, info.get("lock", 0) / LOCK_TARGET_S)
    if frac > 0:
        d.rounded_rectangle((10, by, 10 + (W - 20) * frac, by + 5), 3, fill=(250, 204, 21, 255))
    # ek bilgi satiri (VSI / THR / VOLT / EV)
    x = _chip(d, 8, H - 56, f"VSI {info.get('vsi', 0) or 0:+.1f} m/s",
              GREEN if (info.get("vsi") or 0) >= 0 else AMBER)
    x = _chip(d, x, H - 56, f"THR %{info.get('thr', 0) or 0}")
    volt, cells = info.get("volt"), info.get("cells")
    if volt:
        txt = f"{volt:.1f}V"
        if cells:
            txt += f" · {volt / cells:.2f}V/h"
        x = _chip(d, x, H - 56, txt, RED if cells and volt / cells < 3.4 else WHITE)
    ht = _home_text(info)
    if ht:
        _chip(d, x, H - 56, ht)
    # alt satir
    x = _chip(d, 8, H - 30, f"HIZ {info.get('gs', 0):.0f} m/s")
    x = _chip(d, x, H - 30, f"İRT {info.get('alt', 0):.0f} m")
    x = _chip(d, x, H - 30, info.get("mode", "-"), GREEN if info.get("armed") else WHITE)
    b = info.get("batt")
    x = _chip(d, x, H - 30, f"Pil {b}%" if b is not None else "Pil -", RED if b is not None and b < 25 else WHITE)
    gf = info.get("gf")
    if gf is not None:
        _chip(d, x, H - 30, f"GF {gf:.0f} m", RED if info.get("gf_warn") else WHITE)
    return Image.alpha_composite(base.convert("RGBA"), ov).convert("RGB")

