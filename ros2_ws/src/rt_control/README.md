# rt_control

Yanal/boyuna kontrol düğümleri ve arac-özel drivetrain arabiteri. İki paralel yığın barındırır:
güncel Nav2 tabanlı otonomi (`nav2_translation_node` + `drivetrain_node` + `speed_pid_node`) ve
eski Nav2-öncesi pipeline (`pure_pursuit_node`).

## Düğümler (`scripts/`)

| Düğüm | Görev | Abone | Yayın |
|---|---|---|---|
| `drivetrain_node.py` | **Tekil arabiter.** Nav2/klavye/karar-katmanı override'ını `SystemState`'e göre seçer, bisiklet-modeli dönüşümü (steering_angle↔yaw_rate) yapar. safety_node'un zaten dinlediği eski arayüze yayınlar. | `/decision/system_state`, `/control/nav2_twist`, `/control/keyboard_cmd`, `/decision/direct_override`, `/decision/speed_limit` | `/vehicle/mode`, `/control/cmd_steer`, `/control/cmd_speed`, `/teleop/cmd` |
| `nav2_translation_node.py` | Nav2 controller_server'ın `/cmd_vel` çıktısını ince bir katmanla izole eder. | `/control/nav2_cmd_vel` | `/control/nav2_twist` |
| `speed_pid_node.py` | Boyuna PID+feedforward, geri vites destekli. `nav2_autonomy.launch.py`'de `drivetrain_node`'un hedef hızını gerçek `/control/cmd_speed`'e çevirir. | `/vehicle/state`, `/control/cmd_speed_target` | `/control/cmd_speed` |
| `keyboard_layer_node.py` | Terminal WASD teleop; `teleop_keyboard.py`'nin yerini alır — artık `safety_node`'u atlamaz, `drivetrain_node` üzerinden gider. | — (stdin) | `/control/keyboard_cmd` |
| `pure_pursuit_node.py` | **Eski pipeline** (yalnızca `test_video.launch.py`/`rt_sim/autonomy.launch.py`'de kullanılır, `nav2_autonomy.launch.py`'de DEĞİL). `LaneInfo` sabit ileri referansındaki şerit merkezinden direksiyon açısı hesaplar. | `/perception/lane` | `/control/cmd_steer_raw` |

## Ne zaman hangisi

Güncel otonomi yığını için (`nav2_autonomy.launch.py`): `drivetrain_node` + `nav2_translation_node`
+ `speed_pid_node`. Eski test yığını için (`test_video.launch.py`): `pure_pursuit_node` +
`speed_pid_node`. İkisi de `safety_node`'un tek gate'inden geçer — hiçbir düğüm doğrudan
`gazebo_cmd_bridge`/`hw_gpio_node`'a yazmaz.
