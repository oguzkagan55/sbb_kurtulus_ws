# rt_msgs

Robotaksi'ye özel ROS 2 mesaj tipleri. Kod içermez, sadece `msg/` altındaki tanımları derler.
Diğer tüm `rt_*` paketleri buna bağımlıdır.

## Mesajlar

| Mesaj | Alanlar | Kullanım |
|---|---|---|
| `VehicleCmd` | `header`, `steering_angle` (rad), `speed` (m/s), `brake` (0..1), `emergency` (bool) | Aktüasyona giden nihai/ara komut (`/cmd`, `/control/cmd_steer`, `/control/cmd_speed`, `/teleop/cmd`); `safety_node` nihai `/cmd`'de `header`'ı kendi saatiyle yeniden damgalar |
| `VehicleState` | `header`, `speed`, `steering_angle`, `brake`, `mode` (uint8 enum: `MODE_MANUAL`/`MODE_AUTONOMOUS`/`MODE_EMERGENCY`), `estop_pressed`, `actuation_ready`, `armed`, `fault_code` | Ölçülen araç durumu (`/vehicle/state`); `actuation_ready` ve `armed` ayrı alanlardır (bkz. `docs/GERCEK_DONANIM_ENTEGRASYON_PLANI.md` §2.3) |
| `LaneInfo` | `header` (`base_link`), `reference_distance`, `center_offset`, `heading_error`, `curvature`, `fit_degree` (`CONSTANT/LINEAR/QUADRATIC`), `sample_count`, gözlenen boyuna aralık, `model_confidence`, komşu şerit ofset/geçerlilikleri, `valid` | Sağlamlaştırılmış yerel şerit modeli (`/perception/lane`); `valid` en az iki uzamsal konum ve lineer uyum gerektirir, yanal ofset/başlık/eğrilik için sol pozitiftir |
| `MissionWaypoints` | `geometry_msgs/Point[] waypoints` | Araç ön uç referanslı görev noktaları dizisi (`/mission/waypoints`) |
| `SystemState` | `state` (uint8 enum: EMERGENCY, MANUAL, START, NAVIGATING, SIGN_DETECT, SIGN_ACTION, PARKING, WAIT_FOR_PASSENGER, FINISH) | Karar durum makinesinin tekil çıktısı (`/decision/system_state`) |
| `SignCandidate` | `distance` (m), `bearing` (rad) | Tabela adayı, henüz sınıflandırılmamış (`/perception/sign_candidate`) |
| `SignDetection` | `sign_type` (uint8 enum, 23 tabela sınıfı + PEDESTRIAN/RED_LIGHT/GREEN_LIGHT), `confidence`, `distance`, `valid` | Sınıflandırılmış tabela/ışık/yaya tespiti (`/perception/sign_classified`) |
| `RouteSegment` | `geometry_msgs/PoseStamped[] poses` (map, teğet yaw), `end_type` (uint8 enum: VIA, PASSENGER, PARK_ENTRANCE, FINISH), `end_name` | Rota grafinden çözülen tek bir `NavigateThroughPoses` bacağı (`RoutePlan.segments`) |
| `RoutePlan` | `route_id`, `waypoint_offset`, `feasible`, `error`, `RouteSegment[] segments` | route_planner_node'un kalan görev için çözdüğü rota ve özgün waypoint ofseti (`/planning/route`, latched) |
| `RouteBlockage` | `route_id`, reddedilen `failed_goal`, Nav2 hata kodu/metni | Dubins hedefi Nav2 kurtarmalarından sonra reddedilince geçici kenar yasağı ve yeniden çözüm isteği (`/planning/route_blockage`) |
| `RoadRestriction` | `junction_id` (boş = rotadaki ilk kavşak), `restriction` (uint8 enum: BAN_LEFT/RIGHT/STRAIGHT, ONLY_LEFT/RIGHT/STRAIGHT) | SIGN_ACTION'ın kenar-yasağı bildirimi (`/planning/road_restriction`) |

Yeni bir mesaj eklerken `CMakeLists.txt`'e ekleyip `colcon build --packages-select rt_msgs`
çalıştırmayı unutmayın.
