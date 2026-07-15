# rt_planning

Global/yerel planlama — Nav2'nin kendisi (config `rt_bringup/config/nav2_params.yaml`'da) artı
graf-tabanlı rota planlayıcısı (`route_graph.py` + `route_planner_node.py`, aşağıda), özel bir
MPPI kritik eklentisi ve iki test aracı.

## `scripts/`

| Düğüm | Görev |
|---|---|
| `route_graph.py` | **ROS'suz çekirdek** (rclpy YOK, stdlib + PyYAML): `RouteGraph.load/project_pose/snap_target/solve/resample`. `route_planner_node.py`'nin rclpy sarmalayıcısıdır; `rt_planning/test/`'te build'siz pytest'i var (bkz. aşağıda). |
| `route_planner_node.py` | `planning_mode:=graph` ile waypoint/kısıtları `route_graph.py` üzerinden çözer. Haritasız profilde `planning_mode:=direct`, ham waypoint'leri birer sıralı `RouteSegment` olarak yayınlar. Parametreleri `rt_bringup/config/route_planner.yaml`'da. |
| `manual_nav_goal.py` | **Test aracı.** `rt_decision`'ı atlayıp doğrudan Nav2'nin `navigate_to_pose` action sunucusuna tek seferlik bir hedef gönderir. `rt_decision` ile AYNI ANDA çalıştırılmamalı (ikisi de Nav2'ye hedef gönderir, çakışır). |
| `obstacle_avoider_node.py` | **Eski pipeline** (yalnızca `sensors.launch.py`/`rt_sim/autonomy.launch.py`'de, `nav2_autonomy.launch.py`'de DEĞİL). Pure Pursuit direksiyon çıktısını lidar engel açısı/mesafesiyle birleştirip slalom sakınması uygular. |

## Graf-tabanlı rota planlayıcı (`docs/ROTA_PLANLAYICI_PLANI.md`, GOREV_LISTESI 4.3)

`rt_bringup/maps/route_graph.yaml` (yönlü, şerit-seviyesi hareket-kenarlı graf; kavşaklar,
donel kavşak, durak cepleri, otopark girişi) **kod değil, üretilmiş bir veri dosyasıdır** —
`ros2_ws/src/rt_sim/worlds/generate_track.py`'den türetilir (pistin geometri sabitleriyle TEK
doğruluk kaynağı — `track.sdf`/`track_static.pgm` ile aynı disiplin, bkz. `generate_track.py`
docstring'i "Es-uretim" notu).

**Pist geometrisi değiştiğinde grafı yeniden üretmek için:**
```bash
cd ros2_ws/src/rt_sim/worlds
python3 generate_track.py --graph ../../rt_bringup/maps/route_graph.yaml \
    --graph-png ../../rt_bringup/maps/route_graph_debug.png
```
- `--graph-png` isteğe bağlı debug overlay'i (Pillow gerekir) — kenarlar statik harita rasteri
  üstüne çizilir, roundabout yön/ofset hatası gözle anında görünür.
- Üretim, kendi öz-denetimlerini (kenar-kavis min. dönüş yarıçapı ≥1.9m, her polyline noktası
  statik haritanın sürülebilir hücresinde, U-dönüşü kenarı yok) çalıştırır — biri başarısız
  olursa `AssertionError` ile durur, sessizce bozuk bir graf üretmez.
- `route_graph.yaml` **yeni bir dosya** olduğu için `rt_bringup`'ın `--symlink-install`'i mevcut
  `maps/` dizinini ilk kurulumda symlink'lemez — grafı ilk kez ekliyorsan `colcon build
  --packages-select rt_bringup` ile yeniden derlemen gerekir (bilinen repo tuzağı, bkz.
  `nav2_autonomy.launch.py` `map_yaml` notu).
- Değişiklikten sonra `python3 -m pytest ros2_ws/src/rt_planning/test -v` (build'siz de çalışır)
  ile graf değişmezlerini (bağlantılılık, eğrilik, U-dönüş yokluğu) ve bilinen rota/Dijkstra
  doğruluğunu yeniden doğrula.

## Haritasız doğrudan mod

`nav2_autonomy.launch.py navigation_mode:=mapless`, grafı hiç yüklemeden
`planning_mode:=direct` seçer. Her ham görev waypoint'i ayrı bir Nav2 action bacağıdır; bu,
rolling global costmap'in araç ilerledikçe yeniden merkezlenmesini sağlar. 60 m pencere için
`direct_max_leg_distance: 25.0` sınırı uygulanır ve daha uzak bacak `RoutePlan.feasible=false`
ile reddedilir. Topoloji bulunmadığından yol-kısıtı olayı güvenli alternatif üretemez ve planı
fail-closed durdurur. Bu profilde `odometry_topic=/odometry/local` ve
`direct_frame_id=odom` olduğundan ham waypoint'ler sabit harita/GPS datumunda değil, aracın
başlangıcındaki yerel odometri çerçevesinde yorumlanır.

## `plugins/mppi_lane_critic/` (C++ pluginlib)

Nav2 MPPI controller_server'a yüklenen iki özel kritik, `nav2_params.yaml`'da `FollowPath` ve
`ParkingFollowPath` kritik listelerinde kayıtlı:

- **`mppi::critics::LaneKeepingCritic`** — `/perception/lane`'e (SensorDataQoS) abone olur,
  sabit ileri referanstaki `center_offset`/`heading_error`/`curvature` modelini rollout ufkuna
  taşır. Modeli `CriticData.path` içindeki budanmış global planın aynı ileri referansına yanal
  olarak ilişkilendirir; böylece kamera başka bir görünür koridor çıkarsa rollout'lar rotanın
  seçtiği şeride göre puanlanır. Rota–kamera farkı `route_match_max_distance` veya
  `route_match_max_heading_error` eşiğini aşarsa kritik o çevrimde no-op olur ve Nav2'nin rota
  kritikleri tek başına çalışır. `route_curvature_check_distance` ilerisinde eğrilik yönü rota
  yönüyle çelişirse yalnız eğrilik sıfırlanır. Veri bayatsa (`lane_timeout_sec`, varsayılan 0.5s)
  veya `valid=false` ise de sessizce no-op'tur. Kritik her rollout pozunu değerlendirir, fakat
  yalnız mesajın `observed_min_distance..observed_max_distance` aralığına
  `max_model_extrapolation` kadar yakın noktaları puanlar ve aktif nokta sayısına göre normalize
  eder. `FIT_LINEAR` model `linear_fit_weight_scale` ile azaltılır; tüm modeller
  `model_confidence` ile ölçeklenir ve `min_model_confidence` altında no-op olur.
- **`mppi::critics::CruiseSpeedCritic`** — topic aboneliği yok, rollout hızını `target_speed`
  parametresine göre puanlar (mesafeye bağlı hız tavanı/tabanı rejimi). Budanmış yolun sabit
  ilerideki konum/yön değişimi `path_bend_heading_threshold` değerini aşarsa, dinamik engel
  slalomu ve virajlarda `path_bend_max_speed` çift taraflı hız hedefi uygulanır.

**Not:** Nav2'nin kritik yükleyicisi `critics:` YAML listesindeki çıplak isimleri koşulsuz
`mppi::critics::` ile öneklediğinden, özel bir kritiğin bu ad alanında yaşaması zorunludur
(paketin kendi ad alanı önemli değil).

## Nav2 planlayıcı/kontrolcü seçimi

`DUBIN` / `REEDS_SHEPP` / `REEDS_SHEPP_NAV` planlayıcıları ve `FollowPath` /
`ParkingFollowPath` kontrolcüleri `nav2_params.yaml`'da tanımlıdır; hangisinin kullanılacağı
`rt_decision/decision_node.py`'nin `/planner_selector`/`/controller_selector` yayınlarıyla,
`rt_bringup/config/behavior_trees/navigate_to_pose_robotaksi.xml`'deki BT düğümleri üzerinden
çalışma anında seçilir.
