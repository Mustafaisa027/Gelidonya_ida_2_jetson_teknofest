# CUAV X7 / ArduPilot Rover parametre kontrol listesi

Bu liste bir `.param` dosyasi degildir. Mevcut parametreler once
`PARAM/BACKUP` ile yedeklenmeli, ArduPilot Rover surumu kaydedilmeli ve her
deger Mission Planner'daki o surumun parametre aciklamasiyla dogrulanmalidir.
CUAV X7 karti parametre adlarini belirlemez; anlamlari yuklu ArduPilot
firmware surumu belirler.

## Kritik guvenlik tabani

| Parametre | Baslangic onerisi | Gerekce |
|---|---:|---|
| `ARMING_CHECK` | `1` | Tum pre-arm kontrolleri. Saha testinde `0` kullanma. |
| `ARMING_SKIPCHK` | `0` (firmware'de bu ad varsa) | Yeni dokumandaki ters anlamli karsilik: hicbir kontrolu atlama. |
| `ARMING_REQUIRE` | `1` | Standart arm/disarm davranisi. Firmware listesinde olmayan bir enum degeri girme. |
| `ARMING_NEED_LOC` | `1` (parametre firmware'de varsa) | AUTO/GUIDED gibi konum isteyen modlardan once konum gerektirir. |
| `MOT_SAFE_DISARM` | `1` | Disarm durumunda motor PWM cikisini guvenli tutar. |
| `MIS_DONE_BEHAVE` | `0` | AUTO gorevi bittiginde HOLD davranisi. |
| `FS_ACTION` | `2` | Genel failsafe eylemi HOLD. Saha dinamikleriyle test et. |

`ARMING_CHECK=0` yalnizca pervane/motor enerjisi fiziksel olarak kesilmis
tezgah tanisi icin dusunulebilir. Yarista veya suda kullanilmaz.

Bazi Rover dokumanlarinda `ARMING_REQUIRE=3` pre-arm kontrolleri tamamlaninca
otomatik arm secenegi olarak belgelenir; Rover 4.6.2 uretilmis kararlı parametre
listesinde bu enum gosterilmez. Bu nedenle bu depoda otomatik arm zorlanmadi.
Gercek firmware'in kendi parametre metadata'sinda acikca gorulmedikce deger
`3` girilmemelidir.

## Guc verildiginde tam otomatik hareket (opsiyonel, yuksek risk)

Repo boot'ta yazilimi otomatik baslatir; varsayilan saha davranisi operator
`ARM+AUTO` verdiginde harekettir. ArduPilot tarafinda guc acilisindan sonra
pre-arm kontrolleri tamamlanir tamamlanmaz hareket isteniyorsa resmi
parametrelerdeki yol sudur:

| Parametre | Deger | Kosul |
|---|---:|---|
| `INITIAL_MODE` | `10` | Boot modu AUTO. |
| `ARMING_REQUIRE` | `3` | Yalnizca arac firmware metadata'si bu enumu sunuyorsa. |
| `ARMING_CHECK` | `1` | Tum kontroller acik kalir. |
| `ARMING_NEED_LOC` | `1` | Konum olmadan AUTO baslamaz. |

Bu kombinasyon motorlari fiziksel olarak baslatabilir. Once pervaneler sokuk,
sonra arac bagli/askida, en son dusuk hizli su testi yapilmadan uygulanmaz.
ArduPilot'un daha emniyetli resmi secenegi `AUTO_TRIGGER_PIN` ile fiziksel bir
baslatma anahtari kullanmaktir. Bu depoda yukaridaki FC parametreleri otomatik
yazilmadi; mevcut firmware surumu, ESC failsafe'i ve kill switch gorulmeden
uzaktan uygulamak kritik risk olusturur.

## ZED2i -> MAVROS -> BendyRuler

| Parametre | Baslangic onerisi | Not |
|---|---:|---|
| `PRX1_TYPE` | `2` | MAVLink `OBSTACLE_DISTANCE` proximity kaynagi. |
| `OA_TYPE` | `1` | BendyRuler. |
| `OA_BR_LOOKAHEAD` | `3` m | Jetson 0.30–3.00 m lokal horizon ile eşleşen başlangıç değeri. |
| `OA_MARGIN_MAX` | `1.2` m | Engel güvenlik marjı; koridor kapanması su testinde doğrulanmalı. |
| `AVOID_ENABLE` | `2` veya `3` | `2`: proximity; `3`: fence + proximity. Beacon da kullaniliyorsa `7`. |

`AVOID_ENABLE` bir bitmask'tir: bit 0 fence, bit 1 proximity, bit 2 beacon.
Bu yuzden `3` ve `7` rastgele alternatifler degildir. Kullanilmayan bir
kaynagi etkinlestirmeyin.

Kontrol:

```bash
ros2 topic hz /mavros/obstacle/send
ros2 topic echo --once /mavros/obstacle/send
```

Mission Planner Proximity ekraninda sektorlerin yon ve mesafesini kontrol
edin. Resmi ArduPilot ornegi obstacle verisinin yaklasik 15 Hz gonderilmesini
onerir. Gercek oran arac hizi ve toplam gecikmeyle birlikte degerlendirilir.

## MAVLink seri hatti

- Jetson'un bagli oldugu `SERIALx_PROTOCOL` degeri MAVLink2 olmalidir.
- Ilgili `MAVx_OPTIONS` icinde “Disable MAVLink forwarding” biti (bit 1)
  kapali olmalidir; aksi halde mesaj yonlendirme beklenmedik sekilde kesilebilir.
- Baud degeri hem ArduPilot seri portunda hem `fcu_url` icinde ayni olmalidir.
- Repodaki baslangic degeri `115200`'dur. Kablo/EMI kosullarinda paket kaybi
  olculmeden hiz artirilmaz.

## Failsafe karar tablosu

`FS_THR_ENABLE` ve `FS_GCS_ENABLE` degerlerini kumanda ve GCS baglanti
topolojisine gore secin. “AUTO'da devam et” secenegi parkuru kurtarabilir,
fakat operator baglantisi kesildiginde aracin hareketini surdurur. Varsayilan
degeri sahada kopyalamak yerine su senaryolarini fiziksel kill switch hazirken
tek tek test edin:

1. RC kaybi
2. GCS/MAVLink kaybi
3. Jetson kapanmasi
4. ZED veri kesilmesi
5. GPS/EKF arizasi

Beklenen emniyetli son durum bu proje icin `HOLD`, ardindan operator
kontrollu disarm olmalidir.

## Resmi referanslar

- ArduPilot Rover arming:
  https://ardupilot.org/rover/docs/arming-your-rover.html
- Pre-arm kontrolleri:
  https://ardupilot.ardupilot.org/rover/docs/common-prearm-safety-checks.html
- Rover 4.6.2 parametre listesi:
  https://ardupilot.org/rover/docs/parameters-Rover-stable-V4.6.2.html
- BendyRuler:
  https://ardupilot.ardupilot.org/rover/docs/common-oa-bendyruler.html
- MAVLink obstacle-distance ornegi:
  https://ardupilot.org/rover/docs/common-realsense-depth-camera.html
- Seri port secenekleri:
  https://ardupilot.org/rover/docs/common-serial-options.html
