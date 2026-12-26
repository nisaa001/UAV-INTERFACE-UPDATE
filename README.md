# UAV-INTERFACE
UAV ground control interface for real-time drone telemetry monitoring, flight status visualization, and mission management.

# UAV Controller v2 (Python + MAVLink)

Orijinal `uav_controller_backup_20261204_151318` sürümünün üzerine **tüm güvenlik, telemetri,
UX ve altyapı iyileştirmeleri** uygulanmış sürüm. Arayüz düzeni korunmuştur: harita ortada,
Configurations iki yanda (sol: Bağlantı + Uçuş, sağ: Kamikaze + Geofence/Failsafe),
kamera haritanın sağ üst köşesinde ve HUD bilgileri doğrudan görüntünün üzerinde.

## Kurulum

    kur.bat            (ilk kurulumda bir kez: pip install -r requirements.txt)
    calistir.bat       (veya: python main.py)

Python 3.10+ ve tkinter gerekir. **Python 3.11 / 3.12 önerilir** (3.13+ bazı paketlerle
sorun çıkarabilir; uygulama açılışta uyarı gösterir). Harita karoları internetten iner;
offline mod için tkintermapview önbelleği kullanılır.

## v2'de Eklenenler

### Güvenlik (P0)
- **ARM onayı + pre-arm kontrolü:** GPS fix, pil eşiği ve pusula/barometre/RC sağlığı kontrol
  edilir; başarısızsa uyarı listesi gösterilip onay istenir. DISARM da onay ister.
- **İNİŞ (LAND) butonu:** Sol panelde tek tıkla erişilebilen büyük buton (ArduPlane LAND modu,
  desteklenmezse NAV_LAND komutu).
- **Sesli alarmlar:** Bağlantı koptu, pil kritik (<%15) ve geofence ihlalinde `winsound` ile
  tekrarlı uyarı (5 sn arayla, UI bloklamaz).
- **Bağlantı yokken buton kilidi:** ARM/DISARM/LAND/Takeoff/RTL/Loiter/FENCE/Failsafe butonları
  heartbeat yokken devre dışı; tıklamalarda banner'da geri bildirim.
- **STATUSTEXT → banner:** Otopilotun PreArm/uyarı mesajları doğrudan banner'da görünür.
- **Geofence'i cihaza yaz:** `FENCE_ENABLE=1`, `FENCE_ACTION=1`, `FENCE_MINALT`, `FENCE_MAXALT`
  parametrelerini cihaza gönderir (çokgen geofence yalnızca arayüzde denetlenir).
- **Genişletilmiş failsafe:** `FS_GCS_ENABL=1` ve `BATT_FS_LOW_ACT=2` (düşük pil → RTL) de yazılır.
- **Kamikaze ön kontrolü:** Bağlantı yoksa / araç DISARM ise net hata mesajı; komut sessizce kaybolmaz.

### Telemetri (P1)
- **Yapay ufuk:** HUD sağ üstünde roll/pitch'e göre hareket eden mini horizon.
- **Yeni HUD bilgileri:** VSI (tırmanma hızı), THR %, voltaj + hücre voltajı (V/h),
  eve mesafe ve yön oku (↖↑↗→…), GPS fix adı (3D, DGPS, RTK-F…) + uydu sayısı.
- **Topbar chip'leri:** GPS (fix + uydu) ve Volt eklendi.
- **CSV telemetri kaydı:** Bağlantı varken saniyede 1 satır `kayitlar/telemetri_*.csv`
  (zaman, konum, irtifa, VSI, roll/pitch, hız, throttle, pil, voltaj, akım, mod, fix…).
- **Ev noktası:** `HOME_POSITION` ile haritada "EV" işareti; Testler sayfasında "Ev noktası" satırı.

### UX (P2)
- **config.json kalıcılığı:** Bağlantı türü/port/baud, sunucu, kamera kaynağı, takeoff/irtifa,
  hedef koordinat, geofence limitleri, harita konumu/zoom, pencere boyutu ve tile seçimi saklanır.
- **Otomatik yeniden bağlanma:** Heartbeat 3 sn gelmezse 5 sn arayla en fazla 12 deneme
  (checkbox ile kapatılabilir). Bağlantı nesli sayacı ile eski okuma thread'leri temiz kapatılır.
- **Ayrı kamera kontrolü:** "Kamera bağla/kes" butonu + **Snapshot** (anlık kare → kayitlar/*.jpg).
  Kamera çift tıkla büyüt/küçült.
- **Kayıt:** Video kayıtları artık kameranın gerçek FPS'i ile ve `kayitlar/` klasörüne yazılır
  (eski sürümde 20 FPS sabitti ve çalışma klasörüne yazıyordu).
- **Kısayollar:** `F` İHA'ya odakla · `R` kayıt aç/kapat · `F11` tam ekran · `Esc` acil RTL (onaylı).
  Metin kutularında yazarken kısayollar devre dışı kalır.
- **Offline harita:** "Offline harita" butonu yalnızca önbellekteki karoları kullanır.
- **Günlük penceresi:** MAVLink mesajları + arayüz hataları tek pencerede (eski "Mesajlar" yerine).
- **Dil tutarlılığı:** "Testing" sekmesi → "Testler".

### Altyapı
- **Sysid filtresi (mav_link):** İlk heartbeat'te kilitlenen aracın dışındaki kaynaklar yok sayılır
  (aynı ortamda ikinci araç/telemetri karışması önlenir).
- **Thread güvenliği:** Ping döngüsü artık `StringVar` yerine kopya string okur; parametre yazımı
  arka plan thread'inde (UI donmaz); tick/cam_tick hataları günlüğe düşer.
- **Bağımlılıklar:** requirements.txt üst sınırlarla pinlendi; `calistir.bat` her açılışta pip
  çalıştırmıyor; `kur.bat` tek seferlik kurulum; `build.bat` PyInstaller ile exe üretir;
  `.gitignore` eklendi.

## Bağlantı (değişmedi)

| Tür | Adres alanı | Ne zaman |
|---|---|---|
| Telemetri (Seri) | `COM5` + baud `57600` | Telemetri modemi doğrudan bu programa takılıysa |
| UDP | `14550` | Mission Planner / SITL / MAVProxy UDP 14550'ye yönlendiriyorsa |
| TCP | `127.0.0.1:5760` | MP/SITL TCP sunuyorsa |

Program kendi GCS heartbeat'ini gönderir, veri akışlarını ister; ~3 sn heartbeat gelmezse
**Cihaz** noktası kırmızı olur ve (açıksa) otomatik yeniden bağlanma devreye girer.

## Kendi işinize uyarlayacağınız yerler

- **Rakip tespiti:** `main.py` içinde `app.cam.detector = fonksiyon` (fonksiyon
  `frame_bgr -> (x, y, w, h, güven)` veya `None`). Kilit süresi (4 sn) otomatik sayılır.
- **Sunucu:** ping, `Sunucu IP` portuna TCP bağlantı süresidir. "Koordinatı sunucudan al"
  `http://IP/kamikaze` adresinden `{"lat":..,"lon":..}` bekler.
- **Kayıt klasörü:** `kayitlar/` (video, snapshot, telemetri CSV). `.gitignore`'da hariç tutuldu.

## Dosyalar

`main.py` arayüz · `mav_link.py` MAVLink · `vision.py` kamera + HUD · `params_manager.py` parametreler ·
`calistir.bat` çalıştır · `kur.bat` kurulum · `build.bat` exe paketleme · `.gitignore`

## Notlar / Sınırlar

- Çokgen geofence yalnızca arayüzde uyarı üretir; otopilota yalnızca irtifa sınırı yazılır.
  ArduPilot çokgen fence'ı (FENCE_POINT protokolü) bu sürümde yok.
- `Esc` acil RTL onay ister; onaysız hiçbir kritik komut gönderilmez.
- Sesli alarm yalnızca Windows'ta (`winsound`); Linux/macOS'ta sessiz çalışır.
- Takeoff'un `GUIDED`'da çalışması ArduPlane sürümüne bağlıdır; önce SITL'de deneyin.
