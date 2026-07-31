# Guc acilisi ve tani rehberi

## Beklenen guc-acilis davranisi

`gelidonya-mission.service` boot'ta `system_bringup.launch.py` yigini baslatir.
Mission manager su kosullar tamamlanana kadar `BOOT` durumunda kalir:

- MAVROS CUAV X7'ye bagli
- gecerli GPS fix alindi
- yuklu gorev icinde WP5 mevcut
- `kamikaze_node`, `obstacle_bridge_node` ve `zed_yolo_node` gorunuyor

Kosullar tamamlaninca sistem `READY` olur. Hareket kendiliginden baslamaz;
ArduPilot pre-arm kontrolleri gecip arac `ARM+AUTO` oldugunda Parkur-1
otomatik baslar. Bu ayrim, guc verildigi anda kontrol yaziliminin hazir
olmasini saglar ama motor emniyetini atlamaz.

```bash
sudo systemctl enable gelidonya-mission.service
sudo systemctl restart gelidonya-mission.service
systemctl status gelidonya-mission.service --no-pager
journalctl -u gelidonya-mission.service -b -f
ros2 topic echo /mission/state
```

## Fast DDS `open_and_lock_file failed`

`fastrtps_port7421` benzeri hata genellikle Fast DDS shared-memory portunun
kilitlenemedigini gosterir. Calisan ROS surecleri varken `/dev/shm` dosyalarini
silmek ayni hosttaki diger katilimcilari bozabilir.

Guvenli toparlama sirasi:

```bash
sudo systemctl stop gelidonya-mission.service
ros2 daemon stop
ps -ef | grep -E 'ros2|component_container|mavros|zed' | grep -v grep
fastdds shm clean
sudo systemctl start gelidonya-mission.service
```

`fastdds shm clean` kurulu degilse rastgele dosya silmeyin; once kalan ROS
sureclerini kapatin ve Jetson'u kontrollu yeniden baslatin. CycloneDDS'e gecis
ancak paket kuruluysa ve tum dugumlerle uctan uca test edildiyse yapilmalidir;
tek bir serviste farkli RMW kullanmayin.

## ZED2i kontrolu

```bash
ros2 topic list | grep zed
ros2 topic echo --once /diagnostics
ros2 topic hz /zed/zed_node/rgb/color/rect/image
ros2 topic hz /zed/zed_node/point_cloud/cloud_registered
ros2 topic info /zed/zed_node/rgb/color/rect/image --verbose
```

Gercek topic on-eki farkliysa `mission_params.yaml` icindeki kamera ve point
cloud topiclerini birlikte degistirin. ZED wrapper'daki `general.grab_frame_rate`,
`general.pub_frame_rate` ve `depth.point_cloud_freq` degerlerini `/diagnostics`,
Jetson yuk ve engel verisi gecikmesini birlikte izleyerek ayarlayin.

Koordinat cercevesini varsaymayin: ZED goruntu koordinati x-sag/y-asagi/z-ileri,
ROS REP-103 ise x-ileri/y-sol/z-yuk eksenlerini kullanir. Mevcut
`coordinate_mode: ros` ancak yayinlanan point cloud gercekten ROS cercevesindeyse
dogrudur. Tekneyi sabit tutup bilinen bir engeli sag/sola koyarak sektor yonunu
Mission Planner'da dogrulayin.

## YOLO / TensorRT

Olculen yaklasik 1.9 FPS PyTorch modeli saha icin dusuktur. Kod, `.pt` modeliyle
ayni dizinde ayni ada sahip `.engine` bulursa otomatik olarak TensorRT motorunu
secer; bulamazsa `.pt` ile devam eder.

Engine'i hedef Jetson'da, orada calisan TensorRT/JetPack surumuyle olusturun:

```bash
cd /home/gelidonya_2/obstacle_map_ws
python3 -c "from ultralytics import YOLO; YOLO('yolo_jetson/best2.pt').export(format='engine', imgsz=416, device=0)"
ls -lh yolo_jetson/best2.engine
```

TensorRT plan dosyalari varsayilan olarak TensorRT surumu ve GPU/platforma
baglidir; baska bilgisayarda olusturulmus engine'i kopyalamak guvenilir degildir.

## Jetson guc modu

`nvpmodel -m 0` her Orin Nano/JetPack kombinasyonunda ayni anlama gelmez.
Once mevcut modlari ve sicakligi okuyun:

```bash
sudo nvpmodel -q --verbose
tegrastats
```

Guc butcesi, sogutma ve SKU'ya uygun mod secildikten sonra uzun sureli ZED +
YOLO yuk testi yapin. `jetson_clocks` kullanilacaksa termal kisma ve besleme
gerilimi izlenmelidir.

## Resmi referanslar

- ROS 2 Humble QoS:
  https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html
- ROS 2 RMW secimi:
  https://docs.ros.org/en/humble/How-To-Guides/Working-with-multiple-RMW-implementations.html
- ZED ROS 2 entegrasyonu:
  https://docs.stereolabs.com/docs/integrations/ros-2
- ZED frekans ayari:
  https://docs.stereolabs.com/docs/integrations/ros-2/node-frequency-tuning
- ZED koordinat cerceveleri:
  https://docs.stereolabs.com/docs/development/zed-sdk/modules/positional-tracking/coordinate-frames
- NVIDIA Jetson Orin guc yonetimi:
  https://docs.nvidia.com/jetson/archives/r36.4/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonOrinNanoSeriesJetsonOrinNxSeriesAndJetsonAgxOrinSeries.html
- TensorRT engine uyumlulugu:
  https://docs.nvidia.com/deeplearning/tensorrt/latest/inference-library/engine-compatibility.html
