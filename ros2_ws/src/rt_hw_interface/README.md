# rt_hw_interface

Gerçek araçta donanım aktüasyon köprüsü. Şu an araç kontrolü doğrudan Jetson GPIO pinleri
üzerinden yapılıyor — arada MCU (Arduino/STM32) yok.

## `scripts/hw_gpio_node.py`

**Aktif düğüm.** `/cmd` (`rt_msgs/VehicleCmd`) alır, Jetson.GPIO ile PWM/dijital pinlere yazar
(Jetson.GPIO kurulu değilse mock/log-only moda düşer). Pin ataması: gaz PWM, geri vites dijital,
sağ/sol direksiyon dijital, uyandırma dijital. Ayrıntı ve kablolama uyarıları için
`docs/SISTEM_MIMARISI.md` §6.

## `scripts/teleop_keyboard.py`

**Eski/kullanılmıyor.** `/cmd`'ye doğrudan yazar, `safety_node`'u atlar — hiçbir launch
dosyasından çağrılmıyor, yerini `rt_control/keyboard_layer_node.py` aldı. Silinmedi çünkü
`CMakeLists.txt` hâlâ kuruyor; referans amaçlı bırakıldı.

## `src/hw_interface_node.cpp`

**Derlenmiyor.** Seri/CAN üzerinden bir MCU ile haberleşmeyi hedefleyen C++ node kaynağı var
ama `CMakeLists.txt`'de `add_executable` kaydı yok — bu dosya şu an kurulu/çalıştırılabilir
değil. Gerçek aktüasyon `hw_gpio_node.py` üzerinden yapılıyor.
