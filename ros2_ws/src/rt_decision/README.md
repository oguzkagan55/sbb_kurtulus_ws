# rt_decision

Görev karar katmanı: 9 durumlu bir sonlu durum makinesi (`SystemState`). İki Nav2 action
client'ı sahiplenir. NAVIGATING ve PARKING hedefleri `navigate_to_pose` ile yürütülür;
`navigate_through_poses` istemcisi eski rota profilleriyle uyumluluk için korunur.
`ament_cmake_python` ile kurulu, çok dosyalı bir Python paketidir (`setup.py` yok).

## Yapı

- **`decision_node.py`** — giriş noktası: tüm abonelikler, iki Nav2 action client'ı (paylaşılan
  `_goal_send_seq` sayacıyla), watchdog'lar, `/planner_selector`/`/controller_selector`
  (DUBIN/REEDS_SHEPP, FollowPath/ParkingFollowPath seçimi), `/decision/system_state` ve
  `/planning/road_restriction` yayını.
- **`decision_context.py`** — `DecisionContext`: tüm durum sınıflarının paylaştığı,
  salt-okunur/paylaşımlı veri demeti (pose, rota segmentleri/route_id, tabela tespitleri,
  Nav2 hedef durumu).
- **`states/`** — her `SystemState` değeri için bir `StateController` alt sınıfı
  (`state_controller_base.py`'deki ortak soyut sınıftan türer):
  `state_start.py`, `state_navigating.py`, `state_sign_detect.py`, `state_sign_action.py`,
  `state_parking.py`, `state_wait_for_passenger.py`, `state_finish.py`, `state_manual.py`,
  `state_emergency.py`.

## Çıktı türleri (`ControllerOutput`)

1. `NavGoalOutput(pose, planner_id)` — Nav2'ye (`navigate_to_pose`) tek PARKING hedefi gönderir.
2. `NavThroughPosesOutput(poses, planner_id)` — Nav2'ye (`navigate_through_poses`) segmentin
   kalan pozlarını tek ve kesintisiz NAVIGATING hedefi olarak gönderir.
3. `DirectOverrideOutput(stop=True, ...)` — Nav2'yi atlayıp `drivetrain_node`'a doğrudan komut.
4. `SpeedLimitOutput(max_speed)` — Nav2'nin komutunu değiştirmeden hız tavanı uygular.
5. `RoadRestrictionOutput(restriction, junction_id)` — `/planning/road_restriction` yayınlar
   (SIGN_ACTION, yasak-yon/mecburi-yon tabelaları — bkz. ROTA_PLANLAYICI_PLANI.md M6).

## Topic'ler

- **Abone:** `odometry_topic` (statik profilde `/odometry/filtered`, mapless profilde
  `/odometry/local`), `/planning/route` (latched, route_planner_node'dan),
  `/perception/sign_candidate`, `/perception/sign_classified`, `/safety/estop`,
  `/decision/mode_request`, `/planning/parking_spot`.
- **Yayın:** `/decision/system_state` (latched), `/decision/direct_override`,
  `/decision/speed_limit`, `/planner_selector` (latched), `/controller_selector` (latched),
  `/planning/route_progress` (latched), `/planning/road_restriction`,
  `/planning/route_blockage`.
- **Action client'lar:** `navigate_to_pose` (PARKING), `navigate_through_poses` (NAVIGATING).

## Önemli davranışlar

- Rota `route_planner_node`'dan (`rt_planning`) gelir; `/planning/route`'un `route_id` alanı
  değişince aktif Nav2 hedefi kasıtlı-preemption olarak iptal edilir (retry sayacı bozulmadan,
  bkz. `decision_node._preempt_active_goal`), segmentler yeniden yüklenir.
- NAVIGATING, grafın dönüş yönlendirmelerini ve kesin segment hedefini tek
  `NavigateThroughPoses` action'ında gönderir. Düz ara örnekler, hareketli engel çevresindeki
  manevrayı daraltmamak için elenir. Normal seyir DUBIN'dir; Nav2 başarısızlığında önce
  sıradaki rota kenarı geçici olarak kapatılıp graf yeniden çözülür. Reroute sonrası Dubins de
  tükenirse yalnız bir köşe kurtarma action'ı için REEDS_SHEPP_NAV seçilir. O da başarısızsa
  bu, tipik olarak aracın kendi footprint köşesinin yol kenarı enflasyon bandında kalması
  ("Start occupied" — hiçbir planlayıcı başlangıcı kabul etmez) demektir: sınırlı sayıda kısa
  düz geri kaçış (`nav_unstick_*` parametreleri, `decision.yaml`) sürülüp Dubins yeniden
  denenir; kaçış hakkı da tükenirse araç durur.
- Son `END_FINISH` görev noktası araç ön ucunu referans alır. NAVIGATING, `base_link` pozunu
  `mission_goal_front_offset_m` kadar ileri taşıyıp ham görev noktasına uzaklığı denetler;
  `mission_goal_tolerance_m` içinde kalan Nav2 action'ını başarılı görev olarak iptal eder ve
  `direct_override(stop=True)` üretir. Böylece `base_link` merkezli Nav2 goal checker, ön ucun
  zaten geçtiği hedef için terminal U-dönüşü istemez.
- Haritasız profilde `route_merge_via_segments=false` olduğundan ham waypoint'ler tek tek
  gönderilir; rolling global costmap yalnız sıradaki bacağı çözmek zorundadır.
  `odometry_topic=/odometry/local` sabit GPS datumunu devreden çıkarır;
  `nav_unstick_max_attempts=0` açık-çevrim düz geri kaçışı kapatır.
- `/planning/parking_spot`'u henüz hiçbir düğüm yayınlamıyor — `parking_spot_detector_node`
  yazılmadı (Feature 5.5 açık iş). PARKING durumu bu olmadan zaman aşımına uğrar.
- Evrensel preemption: estop/watchdog → EMERGENCY; taze yaya/ışık tespiti → SIGN_ACTION
  (MANUAL/EMERGENCY hariç); `/decision/mode_request` → MANUAL.
