# rt_localization

GPS+IMU(+sim tekerlek odometrisi) → `map→odom→base_link` TF zincirini kuran çift-EKF +
navsat_transform kablolaması. Asıl EKF/navsat düğümleri bu paketin kodu değil, stok
`robot_localization` paketi binary'leri — `rt_localization` yalnızca launch dosyasıyla onları
birbirine bağlar.

## `launch/dual_ekf_navsat.launch.py`

| Düğüm (robot_localization) | Rol | Parametre dosyası |
|---|---|---|
| `ekf_node` → `ekf_local_node` | `odom→base_link`, ~100Hz. IMU + (sim'de) `/rt_sim/wheel_odometry_cov`'dan yalnızca hızları (vx/vy/vyaw) füzyonlar — x/y/yaw pozisyonu kasıtlı hariç. | `rt_bringup/config/ekf_local.yaml` |
| `navsat_transform_node` | GPS fix + IMU heading → yerel ENU pose, sabit `datum` ile (`track.sdf`'in `<spherical_coordinates>`'ine eşleşir). | `rt_bringup/config/navsat_transform.yaml` |
| `ekf_node` → `ekf_global_node` | `map→odom`, ~30Hz. `ekf_local`'in çıktısı + GPS-türevi odometriyi birleştirip `/odometry/filtered`'i üretir — statik profilde Nav2, rota ve kararın kullandığı map pozu. | `rt_bringup/config/ekf_global.yaml` |

`use_sim_time` argümanı varsayılan `false` (gerçek araç); `nav2_autonomy.launch.py` include
ederken sim için `true`'ya çeker.

`navigation_mode:=mapless`, sabit datumun bilinmeyen sahaya taşınmaması için Nav2/rota/karar
tüketicilerini doğrudan `ekf_local` çıkışı `/odometry/local` ve `odom` çerçevesine geçirir.
Global EKF zinciri launch içinde çalışmayı sürdürebilir, fakat haritasız sürüş ona bağımlı değildir.

## `scripts/manual_mission_waypoints.py`

**Test/geliştirme aracı.** Henüz yazılmamış `geojson_loader`'ın (bkz. GOREV_LISTESI 4.2) yerini
tutar — `waypoints_x`/`waypoints_y` parametre dizileriyle tek bir `MissionWaypoints` mesajı
oluşturup `/mission/waypoints`'e latched (TRANSIENT_LOCAL) yayınlar, sonra ayakta kalır.

## Not

Tekerlek odometrisine covariance enjekte eden `wheel_odometry_covariance_node.py` mantıksal
olarak bu EKF zincirinin parçası olsa da, fiziksel olarak `rt_sim` paketinde yaşar (sim'e özel
olduğu için).
