# Parkur-2 lokal avoidance başlangıç parametreleri

Bu tablo `/home/gelidonya_2/Desktop/njordparam1.param` exportu ile resmi
ArduPilot Rover BendyRuler/parameter dokümantasyonunun karşılaştırmasıdır.
Repository FCU parametresi yazmaz; değerler Mission Planner'da operatör
tarafından, saha doğrulamasından sonra uygulanır.

| Parametre | Export | Başlangıç hedefi | Resmi anlam / karar |
|---|---:|---:|---|
| OA_TYPE | 1 | 1 | 1=BendyRuler |
| PRX1_TYPE | 2 | 2 | 2=MAVLink proximity |
| OA_BR_LOOKAHEAD | 3 | 3.0 | İleri prob mesafesi; 3 m perception horizon ile eşleştirildi |
| OA_MARGIN_MAX | 2 | 1.2 | BendyRuler path-obstacle maksimum güvenlik marjı |
| AVOID_MARGIN | 2 | 1.2 | GPS modlarında objelerden hedeflenen minimum mesafe |
| OA_BR_CONT_ANGLE | 75 | 75 | Büyük bearing değişimine direnç eşiği |
| OA_BR_CONT_RATIO | 1.5 | 1.5 | Önceki/yeni margin oranı bearing sürekliliği eşiği |
| OA_DB_EXPIRE | 10 | 1 | Görüşten çıkan obstacle'ın DB'de tutulduğu saniye |
| OA_DB_SIZE | 100 | 100 | İzlenen maksimum obstacle sayısı |
| OA_DB_QUEUE_SIZE | 80 | 80 | Proximity→database ara buffer boyutu |
| AVOID_BEHAVE | 0 | 0 | 0=Slide, 1=Stop |
| AVOID_BACKUP_DZ | 0.1 | 0.4 | Margin ötesindeki backup dead-zone |
| AVOID_BACKUP_SPD | 0.75 | 0.30 | Maksimum yatay geri kaçış hızı, m/s |
| AVOID_ACCEL_MAX | 3 | 1.2 | Avoidance maksimum ivmesi, m/s² |
| WP_SPEED | 0.9 | 0.60 | Waypoint navigation hedef hızı, m/s |
| CRUISE_SPEED | 1.1 | 0.70 | Auto mod target cruise speed, m/s |
| TURN_RADIUS | 0.9 | 0.9 | Araç dönüş yarıçapı, m |
| WP_RADIUS | 2 | 2 | Waypoint acceptance radius, m |

`OA_DB_RADIUS_MIN`, `OA_DB_BEAM_WIDTH` ve `OA_DB_DIST_MAX` için değişiklik
önerilmez. 0.30–3.00 m sınırı Jetson'ın gerçek LaserScan girişinde uygulanır;
DB parametreleri canlı log olmadan ikinci kez menzil/morfoloji filtresi gibi
kullanılmamalıdır.

`p2_obstacle_clear_wait_s=1.5 s`, hedeflenen `OA_DB_EXPIRE=1 s` değerinden
0.5 s uzundur. Sayaç actual HOLD doğrulandıktan ve obstacle authority
kapatıldıktan sonra işler.

## Mühendislik değerlendirmesi

0.60 m/s hız ve 3.0 m geometrik horizon ideal olarak 5.0 saniye sağlar. Bu,
durma mesafesi değildir; 5 Hz perception/bridge gecikmesi, FCU planlama ve
steering gecikmesi, tekne ataleti, akıntı/rüzgâr ve 0.9 m dönüş yarıçapı gerçek
marjı azaltır. 1.2 m obstacle margin, karşılıklı iki obstacle için yaklaşık
`2 × 1.2 + 2 × 0.15 = 2.7 m` nominal koridor tüketir. 12 m kenar kapısında
kapanma beklenmez; sık/çapraz yerleştirilmiş engellerde BendyRuler'ın iki
marjı üst üste bindiğinde geçerli yol bulunamaması yine canlı test riskidir.
