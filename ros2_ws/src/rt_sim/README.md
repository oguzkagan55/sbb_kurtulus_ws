# rt_sim

Gazebo (gz-sim) simülasyon dünyası, köprü konfigürasyonu ve simülasyona özel yardımcı düğümler.
"Tek kod tabanı, iki arka uç" ilkesinin sim tarafı — gerçek araçtaki `rt_hw_interface`'in
karşılığı.

## Launch dosyaları

| Dosya | Ne başlatır |
|---|---|
| `sim.launch.py` | **Sadece Gazebo + köprü**, otonomi yığını YOK. Gazebo (`track.sdf`, `headless`/`world` argümanları), `robot_state_publisher`, aracı spawn eder, ayrı saat ve sensör `ros_gz_bridge` süreçleri, `gazebo_cmd_bridge.py`, `wheel_odometry_covariance_node.py`. `rt_bringup/nav2_autonomy.launch.py` ile ayrı bir terminalde birlikte çalıştırılır. |
| `autonomy.launch.py` | **Eski/hafif otonomi profili** (Nav2 yok): `lane_detector_node`, `pure_pursuit_node`, `obstacle_avoider_node`, `safety_node`. `sim.launch.py`'yi include etmez, ayrı başlatılmalı. |

`sim.launch.py`, ROS 2 trafiğine ek olarak Gazebo Transport trafiğini de
`GZ_PARTITION=robotaksi_71` ile ayırır. Bu ayar olmadan başka bir Gazebo oturumunun `/clock`
mesajları aynı köprüye ulaşabilir ve TF/Nav2 zamanını bozabilir.

## `scripts/`

| Düğüm | Görev | Abone | Yayın |
|---|---|---|---|
| `gazebo_cmd_bridge.py` | `safety_node`'un nihai `/cmd`'sini Gazebo'nun `AckermannSteering` eklentisi için `Twist`'e çevirir — `drivetrain_node`'un bisiklet-model formülünün TERSİni uygular (steering_angle → yaw_rate). | `/cmd` | `/cmd_vel` |
| `wheel_odometry_covariance_node.py` | `AckermannSteering`'in sıfır-covariance iç odometrisine covariance enjekte eder (yoksa `ekf_local`'in Kalman kazancı patlar) ve frame'leri `odom`/`base_link` olarak yeniden etiketler. Sim'de `speed_pid_node` için `/vehicle/state`'i de bu düğüm üretir. | `/rt_sim/wheel_odometry` | `/rt_sim/wheel_odometry_cov`, `/vehicle/state` |

## `worlds/generate_track.py`

ROS düğümü değil — `track.sdf`/`track_perimeter.sdf` dosyalarını üreten bağımsız bir offline
script. Pist geometrisini değiştirmek için script başındaki koordinatları düzenleyip yeniden
çalıştırın (bkz. `docs/SIM_KULLANIM_KILAVUZU.md`). `(35,10)` hedef yaklaşımındaki iki koni
kapısı yolun karşı taraflarını sırayla kapatarak aracı slaloma zorlar; taşınabilir engel
sözleşmesi gereği statik haritaya işlenmez ve canlı lidar costmap'inde algılanır.

## Köprü yapılandırmaları

- `config/clock_bridge.yaml`: Yalnız `/clock`; kamera/lidar yükünden bağımsız süreçte `CLOCK`
  QoS profiliyle yayınlanır.
- `config/bridge.yaml`: `/camera/image_raw`, `/camera/depth/*`, `/scan`, `/gps/fix`,
  `/imu/data`, `/rt_sim/wheel_odometry`, `/joint_states` ve `/cmd_vel`.
