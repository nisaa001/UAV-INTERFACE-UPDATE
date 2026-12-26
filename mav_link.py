"""MAVLink katmani: seri telemetri, UDP veya TCP uzerinden Mission Planner / ArduPilot ile konusur.

v2 eklemeleri:
- ATTITUDE (roll/pitch/yaw), BATTERY_STATUS (akim), HOME_POSITION (ev noktasi) ayristirilir.
- GLOBAL_POSITION_INT'ten tirmanma hizi (climb) hesaplanir.
- Sysid filtresi: ilk heartbeat'te kilitlenen aracin disindaki kaynaklar yok sayilir.
- land(): ArduPlane LAND modu (desteklenmiyorsa NAV_LAND komutu).
"""
import math
import threading
import time

from pymavlink import mavutil
try:
    from serial.tools import list_ports
except Exception:                                                       # noqa: BLE001
    list_ports = None

mavlink = mavutil.mavlink

# SYS_STATUS sensor bitleri
SENSOR_MAG, SENSOR_BARO, SENSOR_GPS, SENSOR_RC = 4, 8, 32, 65536

PLANE_MODES = ["MANUAL", "FBWA", "FBWB", "CRUISE", "AUTO", "RTL", "LOITER", "GUIDED", "TAKEOFF", "QHOVER"]

# GPS_RAW_INT.fix_type -> okunabilir ad
FIX_NAMES = {0: "Yok", 1: "Yok", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK-F", 6: "RTK-X", 7: "Statik", 8: "PPP"}


def list_serial_ports():
    """Sistemdeki seri (COM) portlari listeler."""
    if list_ports is None:
        return []
    return [p.device for p in list_ports.comports()]


def detect_mavlink_port(bauds=(57600, 115200, 921600, 38400, 19200, 9600), timeout=0.8):
    """Bagli seri portlari tarayarak MAVLink heartbeat veren ilk (port, baud) ciftini dondurur."""
    for port in list_serial_ports():
        for baud in bauds:
            m = None
            try:
                m = mavutil.mavlink_connection(port, baud=int(baud), source_system=255, source_component=190)
                hb = m.wait_heartbeat(timeout=timeout)
                if hb is not None:
                    return port, str(baud)
            except Exception:                                           # noqa: BLE001
                pass
            finally:
                try:
                    if m:
                        m.close()
                except Exception:                                       # noqa: BLE001
                    pass
    return None, None


def make_conn_string(kind, addr):
    """Arayuzdeki baglanti turunu pymavlink baglanti dizisine cevirir."""
    addr = addr.strip()
    if kind.startswith("Telemetri"):
        return addr                                   # ornek: COM5 veya /dev/ttyUSB0
    if kind.startswith("UDP"):                        # ornek: 14550 veya udpin:0.0.0.0:14550
        if addr.startswith("udp"):
            return addr
        return f"udpin:0.0.0.0:{addr}" if addr.isdigit() else f"udpin:{addr}"
    return addr if addr.startswith("tcp") else f"tcp:{addr}"   # ornek: 127.0.0.1:5760


class MavLink:
    def __init__(self, log=print):
        self.log = log
        self.m = None
        self.running = False
        self.connected = False            # heartbeat geliyor mu
        self.locked = False               # sysid kilidi kuruldu mu
        self.last_hb = 0.0
        self.sysid = self.compid = 1
        self.s = dict(mode="-", armed=False, lat=None, lon=None, alt_rel=0.0, hdg=0.0, gs=0.0, airspeed=0.0,
                      batt=None, volt=None, current=None, fix=0, sats=0, hdop=99.0, wp_dist=0.0, wp_seq=0,
                      wp_total=0, sens_present=0, sens_health=0, throttle=0,
                      roll=0.0, pitch=0.0, yaw=0.0, climb=0.0,
                      home_lat=None, home_lon=None, home_alt=None)
        self.params, self.param_count = {}, 0
        self.mission, self._mission_ok, self._auto_start_mission = [], None, False
        self._lock = threading.Lock()
        self._tx = threading.Lock()
        self._gen = 0                     # baglanti nesli: eski okuma thread'leri ciksin
        self.messages = []                # (zaman, seviye, metin)

    # ---------------------------------------------------------------- baglanti
    def connect(self, conn, baud=57600, on_done=None):
        def work():
            try:
                self.m = mavutil.mavlink_connection(conn, baud=int(baud), source_system=255, source_component=190)
                self.running = True
                self.locked = False
                self._gen += 1
                threading.Thread(target=self._loop, args=(self._gen,), daemon=True).start()
                self.log(f"Baglanti acildi: {conn}")
                ok, err = True, ""
            except Exception as e:                                      # noqa: BLE001
                ok, err = False, str(e)
            if on_done:
                on_done(ok, err)
        threading.Thread(target=work, daemon=True).start()

    def disconnect(self):
        self.running = False
        self.connected = False
        self.locked = False
        self._gen += 1                    # eski okuma dongusu bir sonraki turda cikar
        try:
            if self.m:
                self.m.close()
        except Exception:                                               # noqa: BLE001
            pass
        self.m = None

    def snapshot(self):
        with self._lock:
            d = dict(self.s)
        d["link"] = self.running and (time.time() - self.last_hb) < 3.0
        return d

    # ---------------------------------------------------------------- okuma dongusu
    def _loop(self, gen):
        last_tx = 0.0
        while self.running and self.m and gen == self._gen:
            try:
                now = time.time()
                if now - last_tx > 1.0:
                    with self._tx:
                        self.m.mav.heartbeat_send(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                    last_tx = now
                msg = self.m.recv_match(blocking=True, timeout=0.2)
                if msg is not None:
                    self._handle(msg)
            except Exception as e:                                      # noqa: BLE001
                if self.running:
                    self.log(f"Okuma hatasi: {e}")
                    time.sleep(0.5)

    def _handle(self, msg):
        t = msg.get_type()
        if t == "BAD_DATA":
            return
        src = msg.get_srcSystem()
        if t == "HEARTBEAT":
            # GCS / kamera / gimbal gibi otopilot olmayan kaynaklari yok say
            if msg.autopilot == mavlink.MAV_AUTOPILOT_INVALID or msg.type in (6, 18, 26, 27):
                return
            if self.locked and src != self.sysid:
                return                      # baska bir aracin heartbeat'i: yok say
            with self._lock:
                first = not self.connected
                self.sysid, self.compid = src, msg.get_srcComponent()
                self.locked = True
                self.last_hb, self.connected = time.time(), True
                self.s["mode"] = mavutil.mode_string_v10(msg)
                self.s["armed"] = bool(msg.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if first:
                threading.Thread(target=self._on_first_hb, daemon=True).start()
            return
        if self.locked and src != self.sysid:
            return                          # sysid filtresi
        with self._lock:
            s = self.s
            if t == "GLOBAL_POSITION_INT":
                s.update(lat=msg.lat / 1e7, lon=msg.lon / 1e7, alt_rel=msg.relative_alt / 1000.0,
                         climb=-msg.vz / 100.0)
            elif t == "ATTITUDE":
                s.update(roll=math.degrees(msg.roll), pitch=math.degrees(msg.pitch), yaw=math.degrees(msg.yaw))
            elif t == "VFR_HUD":
                s.update(gs=msg.groundspeed, airspeed=msg.airspeed, hdg=msg.heading, throttle=msg.throttle)
            elif t == "SYS_STATUS":
                s.update(batt=msg.battery_remaining if msg.battery_remaining >= 0 else None,
                         volt=msg.voltage_battery / 1000.0, sens_present=msg.onboard_control_sensors_present,
                         sens_health=msg.onboard_control_sensors_health)
            elif t == "BATTERY_STATUS":
                if msg.current_battery >= 0:
                    s["current"] = msg.current_battery / 100.0
                if s["batt"] is None and msg.battery_remaining >= 0:
                    s["batt"] = msg.battery_remaining
            elif t == "GPS_RAW_INT":
                s.update(fix=msg.fix_type, sats=msg.satellites_visible, hdop=msg.eph / 100.0)
            elif t == "HOME_POSITION":
                s.update(home_lat=msg.latitude / 1e7, home_lon=msg.longitude / 1e7, home_alt=msg.altitude / 1000.0)
            elif t == "NAV_CONTROLLER_OUTPUT":
                s["wp_dist"] = msg.wp_dist
            elif t == "MISSION_CURRENT":
                s["wp_seq"] = msg.seq
                s["wp_total"] = getattr(msg, "total", 0) or s["wp_total"]
            elif t == "STATUSTEXT":
                self.messages.append((time.time(), msg.severity, msg.text))
                del self.messages[:-200]
            elif t == "PARAM_VALUE":
                self.params[msg.param_id] = msg.param_value
                self.param_count = msg.param_count
        # kilit disinda calisan islemler
        if t in ("MISSION_REQUEST_INT", "MISSION_REQUEST"):
            self._send_mission_item(msg.seq)
        elif t == "MISSION_ACK":
            self._mission_ok = msg.type == 0
            self.log("Rota yuklendi" if self._mission_ok else f"Rota reddedildi (kod {msg.type})")
            if self._mission_ok and self._auto_start_mission:
                self._auto_start_mission = False
                self.set_mode("AUTO")
        elif t == "COMMAND_ACK" and msg.result != 0:
            self.log(f"Komut {msg.command} reddedildi (sonuc {msg.result})")

    def _on_first_hb(self):
        self.log(f"Heartbeat alindi (sys {self.sysid}). Veri akislari isteniyor.")
        for _ in range(2):
            with self._tx:
                self.m.mav.request_data_stream_send(self.sysid, self.compid, mavlink.MAV_DATA_STREAM_ALL, 5, 1)
            time.sleep(0.5)


    # ---------------------------------------------------------------- komutlar
    def _ok(self):
        if not (self.m and self.connected):
            self.log("Cihaz bagli degil")
            return False
        return True

    def command(self, cmd, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        if self._ok():
            with self._tx:
                self.m.mav.command_long_send(self.sysid, self.compid, cmd, 0, p1, p2, p3, p4, p5, p6, p7)

    def arm(self, on=True):
        self.command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1 if on else 0)

    def set_mode(self, name):
        if self._ok():
            name_u = str(name).strip().upper()
            try:
                mapping = self.m.mode_mapping() or {}
                if name_u in mapping:
                    mode_id = mapping[name_u]
                    with self._tx:
                        self.m.mav.command_long_send(
                            self.sysid, self.compid, mavlink.MAV_CMD_DO_SET_MODE, 0,
                            mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id, 0, 0, 0, 0, 0)
                        self.m.set_mode(mode_id)
                else:
                    with self._tx:
                        self.m.set_mode(name_u)
                self.log(f"Mod komutu gonderildi: {name_u}")
            except Exception as e:                                      # noqa: BLE001
                self.log(f"Mod degistirilemedi ({name_u}): {e}")

    def mode_names(self):
        try:
            return sorted(self.m.mode_mapping().keys()) if self.m and self.m.mode_mapping() else PLANE_MODES
        except Exception:                                               # noqa: BLE001
            return PLANE_MODES

    def takeoff(self, alt):
        if not self._ok():
            return
        mapping = self.m.mode_mapping() or {}
        if "TAKEOFF" in mapping:
            self.set_mode("TAKEOFF")
        else:
            self.set_mode("GUIDED")
        self.command(mavlink.MAV_CMD_NAV_TAKEOFF, 15, 0, 0, float("nan"), 0, 0, float(alt))

    def goto(self, lat, lon, alt):
        """GUIDED modda 'buraya git' (LOITER/MANUAL/FBWA modundan cikarak hedefe yonelir)."""
        if not self._ok():
            return
        if self.s.get("mode", "").upper() != "GUIDED":
            self.set_mode("GUIDED")
            time.sleep(0.1)
        with self._tx:
            self.m.mav.command_int_send(
                self.sysid, self.compid, mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                mavlink.MAV_CMD_DO_REPOSITION, 0, 0, -1, 1, 0, float("nan"),
                int(lat * 1e7), int(lon * 1e7), float(alt))
            # ArduPlane uyumlulugu icin Guided mission_item_int (current=2)
            self.m.mav.mission_item_int_send(
                self.sysid, self.compid, 0, mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                mavlink.MAV_CMD_NAV_WAYPOINT, 2, 1, 0, 0, 0, 0,
                int(lat * 1e7), int(lon * 1e7), float(alt))

    def land(self, lat=None, lon=None):
        """Inis: varsa LAND/QLAND modu, yoksa GUIDED + NAV_LAND komutu."""
        if not self._ok():
            return
        mapping = self.m.mode_mapping() or {}
        if "LAND" in mapping:
            self.set_mode("LAND")
            return
        if "QLAND" in mapping:
            self.set_mode("QLAND")
            return
        self.set_mode("GUIDED")
        la = float(lat) if lat is not None else float(self.s.get("lat") or 0.0)
        lo = float(lon) if lon is not None else float(self.s.get("lon") or 0.0)
        self.command(mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, la, lo, 0.0)

    def servo(self, channel, pwm):
        self.command(mavlink.MAV_CMD_DO_SET_SERVO, channel, pwm)

    # ---------------------------------------------------------------- parametreler
    def request_params(self):
        if self._ok():
            self.params.clear()
            with self._tx:
                self.m.mav.param_request_list_send(self.sysid, self.compid)

    def set_param(self, name, value):
        if self._ok():
            pid = str(name).strip().encode("ascii")[:16]
            with self._tx:
                self.m.mav.param_set_send(self.sysid, self.compid, pid, float(value),
                                          mavlink.MAV_PARAM_TYPE_REAL32)
            self.params[str(name).strip()] = float(value)

    # ---------------------------------------------------------------- rota (mission) yukleme
    def upload_mission(self, wps, alt, auto_start=True):
        """wps: [(lat, lon), ...] veya dict listesi -> 0: home, 1..n: mission items."""
        if not self._ok() or not wps:
            return
        home = self.s["lat"] or (wps[0]["lat"] if isinstance(wps[0], dict) else wps[0][0]), \
               self.s["lon"] or (wps[0]["lon"] if isinstance(wps[0], dict) else wps[0][1])
        items = [{"lat": home[0], "lon": home[1], "alt": 0.0, "cmd": mavlink.MAV_CMD_NAV_WAYPOINT,
                  "p1": 0, "p2": 0, "p3": 0, "p4": 0}]
        for w in wps:
            if isinstance(w, dict):
                items.append({
                    "lat": float(w["lat"]), "lon": float(w["lon"]),
                    "alt": float(w.get("alt", alt)),
                    "cmd": int(w.get("cmd", mavlink.MAV_CMD_NAV_WAYPOINT)),
                    "p1": float(w.get("p1", 0)), "p2": float(w.get("p2", 0)),
                    "p3": float(w.get("p3", 0)), "p4": float(w.get("p4", 0)),
                })
            else:
                items.append({"lat": float(w[0]), "lon": float(w[1]), "alt": float(alt),
                              "cmd": mavlink.MAV_CMD_NAV_WAYPOINT, "p1": 0, "p2": 0, "p3": 0, "p4": 0})
        self.mission = items
        self._mission_ok = None
        self._auto_start_mission = auto_start
        with self._tx:
            self.m.mav.mission_count_send(self.sysid, self.compid, len(self.mission))
        with self._lock:
            self.s["wp_total"] = len(self.mission)

    def _send_mission_item(self, seq):
        if seq >= len(self.mission):
            return
        it = self.mission[seq]
        with self._tx:
            self.m.mav.mission_item_int_send(
                self.sysid, self.compid, seq, mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                it["cmd"], 1 if seq == 0 else 0, 1,
                it["p1"], it["p2"], it["p3"], it["p4"],
                int(it["lat"] * 1e7), int(it["lon"] * 1e7), it["alt"])


def dist_m(a_lat, a_lon, b_lat, b_lon):
    r = 6371000.0
    p1, p2 = math.radians(a_lat), math.radians(b_lat)
    dp, dl = p2 - p1, math.radians(b_lon - a_lon)
    h = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(h))


def bearing_deg(a_lat, a_lon, b_lat, b_lon):
    """a noktasindan b noktasina pusula yonu (0=Kuzey, saat yonunde)."""
    p1, p2 = math.radians(a_lat), math.radians(b_lat)
    dl = math.radians(b_lon - a_lon)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def dist_to_polygon_m(lat, lon, poly):
    """Noktanin cokgenin kenarlarina en kisa mesafesi (m) ve iceride mi oldugu."""
    if len(poly) < 3:
        return None, True
    k = 111320.0
    cx = math.cos(math.radians(lat))
    pts = [((p[1] - lon) * k * cx, (p[0] - lat) * k) for p in poly]
    best, inside = 1e18, False
    for i in range(len(pts)):
        (x1, y1), (x2, y2) = pts[i], pts[(i + 1) % len(pts)]
        if (y1 > 0) != (y2 > 0) and x1 + (0 - y1) / (y2 - y1) * (x2 - x1) > 0:
            inside = not inside
        dx, dy = x2 - x1, y2 - y1
        u = 0 if dx == dy == 0 else max(0, min(1, -(x1 * dx + y1 * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(x1 + u * dx, y1 + u * dy))
    return best, inside

