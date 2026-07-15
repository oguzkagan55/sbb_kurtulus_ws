# rt_safety

Aktüasyona giden **tek gate**. `safety_node.cpp` (C++), 50Hz'de (20ms zamanlayıcı) çalışan
merkezi komut mux'ı ve watchdog'tur — hiçbir düğüm bunu atlayıp doğrudan `gazebo_cmd_bridge`/
`hw_gpio_node`'a yazmamalıdır.

## `safety_node` (`src/safety_node.cpp`)

**Abone:** `/teleop/cmd`, `/control/cmd_steer`, `/control/cmd_speed` (hepsi `rt_msgs/VehicleCmd`),
`/safety/estop` (`Bool`), `/vehicle/mode` (`String`), `/sensor/ums1` (`Float32`).

**Yayın:** `/cmd` (`rt_msgs/VehicleCmd`, nihai arabitre edilmiş komut), `/safety/override_notify`
(`Bool`).

**Mantık (öncelik sırasıyla):**
1. `estop_active` VEYA `ums_distance < 0.6m` → sert fren/acil durdurma, her şeyi ezer.
2. `MANUAL` modda `/teleop/cmd` kullanılır (0.5s watchdog).
3. `AUTONOMOUS` modda `/control/cmd_steer` + `/control/cmd_speed` kullanılır (her biri 2.0s
   watchdog; komut bayatlarsa hız sıfıra çekilir).

Bu düğüm `drivetrain_node`'un ürettiği komutları arabitre eder; kendisi `SystemState`'i veya
Nav2'yi bilmez — yalnızca yukarıdaki eski/sabit arayüzü dinler, mode-agnostik kalır.
