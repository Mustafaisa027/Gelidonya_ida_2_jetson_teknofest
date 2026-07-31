# Muhendislik degisiklik kaydi — 2026-07-31

Mimari korunarak yapilan degisiklikler:

1. `mission_manager_node`
   - Alt-sistem servisleri hazir degilse veya istegi reddederse periyodik retry.
   - Durum mesaji, istenen degeri degil servis tarafindan onaylanan degeri yayar.
   - Donanim YAML'inda MAVROS, GPS, WP5 ve kritik companion dugumleri BOOT kapisi.
2. `kamikaze_node`
   - Parkur-3'ten cikista eski hiz/setpoint ve temas sayaci temizlenir; sifir
     hiz komutu yayinlanir.
3. `iha_color_receiver_node`
   - MAVLink STATUSTEXT icinde rastgele alt-dize eslesmesi kaldirildi.
   - Yalnizca `COLOR:<renk>` veya `RENK:<renk>` protokolu kabul edilir.
   - Donanimsiz test icin `manual` kaynak modu eklendi.
4. `sim_mavros_node`
   - En son gelen GUIDED komutu kazanir. P3 hiz komutu P2'nin eski global
     hedefi tarafindan artik ezilmez.
5. `test_parkur.launch.py`
   - `target_color` launch argumani artik gercekten renk alicisina aktarilir;
     sabit `red` servis cagrisi kaldirildi.
6. `zed_yolo_node`
   - Ayni dizindeki `.engine` otomatik secilir; yoksa `.pt` fallback korunur.
7. systemd
   - ROS'a SIGINT ile kontrollu kapanis, stop timeout, satir tamponlamasiz log
     ve acik ROS domain ayari eklendi.
8. Saha dokumani
   - CUAV X7 / ArduPilot parametre kontrolu, Fast DDS tani, ZED cerceve/frekans,
     TensorRT ve Jetson guc kontrol adimlari eklendi.
9. Jetson manuel entegrasyon testi
   - PRX1 MAVLink pre-arm kontrolu icin engel akisi BOOT/READY'de etkinlestirildi;
     P1'e geciste tekrar kapatilir.
   - Jetson thermal sysfs okuma hatasi kara kutuyu artik dusurmez.
   - systemd baslangicinda ZED workspace ortami acikca yuklenir.

Bilincli olarak yapilmayanlar:

- `ARMING_CHECK=0` veya firmware'de dogrulanmamis otomatik arm ayari yapilmadi.
- `send_velocity` gercek arac YAML'inda `false` kaldi. P3 hareketi, pervane
  sokuk kuru test ve kill switch'li dusuk hizli su testinden sonra bilincli
  olarak etkinlestirilmelidir.
- Fast DDS hatasi icin calisirken `/dev/shm` silen otomatik komut eklenmedi.
- ArduPilot parametreleri uzaktan araca yazilmadi; firmware ve mekanik kurulum
  gorulmeden bunu yapmak guvenli degildir.
