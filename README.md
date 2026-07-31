# Gelidonya IDA 2 — Jetson / CUAV X7

ROS 2 Humble, MAVROS, ArduPilot Rover, ZED2i ve YOLO tabanli otonom IDA
gorev yazilimi.

Saha kurulumu ve kritik kontroller:

- [CUAV X7 / ArduPilot parametre kontrol listesi](docs/CUAV_X7_ROVER_PARAMETERS.md)
- [Guc acilisi, ROS 2 ve Jetson tani rehberi](docs/POWER_ON_AND_DIAGNOSTICS.md)
- [Muhendislik degisiklik kaydi](docs/ENGINEERING_CHANGES_2026-07-31.md)
- [Test kontrol listesi](TEST_CHECKLIST.md)

> Guvenlik: boot'ta ROS yigini otomatik baslar. Aracin hareketi varsayilan
> olarak ArduPilot pre-arm kontrolleri tamamlandiktan ve operator/FC `ARM+AUTO`
> verdikten sonra baslar. `ARMING_CHECK=0` saha icin kullanilmaz.
..........
