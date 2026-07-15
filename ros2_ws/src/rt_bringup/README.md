# rt_bringup

Sistemi başlatan launch dosyaları, parametre YAML'ları, haritalar ve RViz config'leri. Kod
içermez — tüm `rt_*` düğümlerini burada tanımlı profillerden biriyle ayağa kaldırırsınız.

## Launch profilleri (`launch/`)

| Dosya | Ne zaman kullanılır |
|---|---|
| `nav2_autonomy.launch.py` | **Güncel otonomi yığını.** Varsayılan `navigation_mode:=static`; kontrollü haritasız kullanım için `navigation_mode:=mapless`. Nav2 + `rt_localization` + `rt_decision` + `rt_control`/`rt_safety` başlar. Gazebo/donanım köprüsünü İÇERMEZ. |
| `sensors.launch.py` | Gerçek araçta sadece sensörler + `rt_hw_interface` + şerit tespiti — otonomi/Nav2 yok. |
| `test_video.launch.py` | Eski (Nav2 öncesi) tam manuel-fizik test yığını: Pure Pursuit + PID + lidar engel sakınma. `nav2_autonomy.launch.py` ile paralel, birbirinden bağımsız bir profil. |
| `device_probe.py` | Launch dosyası değil, yardımcı modül — kamera/lidar'ı sabit `/dev/ttyUSB0` yerine USB VID:PID ile bulur (`config/devices.yaml`). |

## Config (`config/`)

- `devices.yaml` — sensör USB kimlikleri (VID:PID).
- `nav2_params.yaml` — Nav2 sunucuları (controller/planner/behavior/bt_navigator), MPPI kritik
  ağırlıkları, `mppi_lane_critic` parametreleri.
- `mapless_mode.yaml` — yalnız `navigation_mode:=mapless` seçildiğinde diğer YAML'ların üzerine
  uygulanan düşük-hız, lidar-only rolling-costmap ve doğrudan-waypoint ayarları.
- `ekf_local.yaml`, `ekf_global.yaml`, `navsat_transform.yaml` — `rt_localization`'ın çift-EKF
  zinciri.
- `behavior_trees/navigate_to_pose_robotaksi.xml` — Nav2 stok BT'sinin kopyası; planner/controller
  seçimini `/planner_selector`/`/controller_selector` topic'lerinden okuyacak şekilde uyarlanmış.

## Diğer

- `maps/` — statik costmap haritaları (bkz. `docs/STATIK_HARITA_PLANI.md`).
- `rviz/` — RViz görselleştirme config'leri.

Tüm ayarlanabilir değerler (hız limiti, PID kazançları, MPPI kritik ağırlıkları) `config/`
altındaki YAML'larda tutulur — kod içine sabit değer gömülmez.

## Haritasız profil

```bash
ros2 launch rt_bringup nav2_autonomy.launch.py navigation_mode:=mapless
```

Bu profil `map_server`'ı başlatmaz; yerel ve global costmap yalnız lidar
`obstacle_layer` + `inflation_layer` ile çalışır, global costmap 60×60 m rolling penceredir.
Rota grafı yerine ham görev waypoint'leri sırayla Nav2'ye verilir ve hız 1.0 m/s ile
sınırlandırılır. Nav2, rota planlayıcı ve karar düğümü sabit GPS datumuna bağlı `map` yerine
`/odometry/local` kaynağındaki yerel `odom` çerçevesini kullanır. Hedef koordinatları araç
başlangıcındaki bu çerçevede verilmeli ve her bacak en fazla 25 m olmalıdır.

Bu bir SLAM veya otomatik harita-tanıma modu değildir. Görülmeyen hücreler planlama için serbest
kabul edilir; yol topolojisi, POI ve tabela-kısıtı reroute'u yoktur. Yol kısıtı alınırsa araç
fail-closed durur. Modlar sürüş sırasında sıcak değiştirilmez; doğru profil launch anında açıkça
seçilir.
