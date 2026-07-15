# rt_description

Aracın URDF/xacro modeli: TF ağacı, sensör çerçeveleri, Gazebo eklenti tanımları. Düğüm
içermez — `robot_state_publisher`'a beslenen statik model tanımıdır.

## `urdf/`

| Dosya | İçerik |
|---|---|
| `robotaksi.urdf.xacro` | **Ana model.** `base_link` + sensör link'leri (laser, camera_link, imu_link, gps_link, depth_camera_link), Ackermann şasi geometrisi (300×170×160 cm, dingil 2.7m). `robotaksi.gazebo.xacro`'yu include eder. `sim.launch.py`/`sensors.launch.py`'nin kullandığı dosya budur. |
| `robotaksi.gazebo.xacro` | Gazebo eklentileri: `AckermannSteering`, `Imu`, `NavSat`, `rgbd_camera` (D455), `gz-sim-joint-state-publisher-system`. Sensör montaj ölçüleri (ör. lidar/kamera konisi çakışması notu) burada. |
| `robotaksi.xacro` | `rsp.launch.py`'nin kullandığı alternatif/eski model dosyası. |

## `launch/`

- **`description.launch.py`** — `robotaksi.urdf.xacro`'dan `robot_state_publisher` başlatır;
  `sensors.launch.py` tarafından include edilir. Aktif olarak kullanılan dosya budur.
- **`rsp.launch.py`** — `robotaksi.xacro`'yu kullanan alternatif başlatıcı; başka hiçbir launch
  dosyasından referans verilmiyor, muhtemelen eski/deneysel.

Sensör montaj ölçüleri ve araç fiziksel parametreleri (dingil, iz, min dönüş yarıçapı) burada
tek kaynaktan tanımlıdır — `rt_bringup/config/`'teki YAML'lar bunları tekrarlamaz.
