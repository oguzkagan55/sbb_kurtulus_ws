# SBB KURTULUŞ — Robotaksi Otonom Araç Yazılımı

TEKNOFEST **Robotaksi-Binek Otonom Araç Yarışması** (Özgün Araç Kategorisi) için hazırladığımız
yazılım projesidir. Bu depo, aracın algılama, karar, kontrol ve aktüasyon zincirini (ROS 2
tabanlı) içerir.

---

## Proje özeti

| Konu | Değer |
|---|---|
| Takım | SBB KURTULUŞ (Samsun Keşif Kampüsü) |
| Kategori | Özgün Araç |
| Başvuru ID | 4880342 |
| Bilgisayar | NVIDIA Jetson Orin Nano 16GB |
| Kamera | Logitech C920 Pro HD (1080p30) |
| LiDAR | RPLIDAR A3M1 (2D, 360°) |
| Konum | GPS + IMU |
| Çatı | ROS 2 Humble (Ubuntu 22.04 / JetPack 6) — hedef platform, araç/Jetson üzerinde. Geliştirme makinelerinde (WSL vb.) ROS 2 Jazzy kullanılmaktadır. |
| Simülasyon | Gazebo Harmonic (gz-sim) + ros_gz |
| Diller | Python (algılama/karar), C++ (kontrol/donanım köprüsü) |

## Yaklaşan teslimler

| Teslim | Tarih |
|---|---|
| Araç Test Videosu | 1 Temmuz 2026, 17:00 |
| Simülasyon Raporu + Video | 15 Temmuz 2026, 17:00 |
| Finalist ilanı | 23 Temmuz 2026 |
| Test dönemi + Final | Ağustos 2026 |

> Şu anki önceliğimiz Faz 1 — Araç Test Videosu.

---

## Hızlı başlangıç

```bash
# 1) Workspace'i derle
cd ros2_ws && colcon build --symlink-install && source install/setup.bash

# 2) Simülasyon + güncel Nav2 otonomi yığını (iki terminal)
ros2 launch rt_sim sim.launch.py
ros2 launch rt_bringup nav2_autonomy.launch.py

# Statik haritanın olmadığı, kontrollü düşük hızlı profil:
ros2 launch rt_bringup nav2_autonomy.launch.py navigation_mode:=mapless

# veya tek komutla, sağlık kontrolleriyle:
./autonav_sim.py -x 20 -y 0 --headless
# haritasız profil testi:
./autonav_sim.py -x 20 -y 0 --headless --navigation-mode mapless

# 3) Gerçek araçta sadece sensörler (otonomi yok)
ros2 launch rt_bringup sensors.launch.py

# 4) Eski Nav2-öncesi test yığını (paralel, ayrı profil)
ros2 launch rt_bringup test_video.launch.py
```

`mapless` hedefleri, aracın başlangıcındaki yerel `odom` çerçevesine göre tanımlıdır; bu profil
sabit bir GPS datumuna, `map_server`'a veya rota grafına ihtiyaç duymaz. SLAM yapmaz ve otomatik
olarak seçilmez.

Her paketin kendi launch/node listesi için ilgili `ros2_ws/src/<paket>/README.md` dosyasına
bakınız.

## Çalışma prensiplerimiz

1. **Test ede ede ilerliyoruz.** Bir faz, doğrulama testini geçmeden tamamlandı olarak
   işaretlenmez.
2. **Güvenlik her zaman önceliklidir.** E-stop / UMS-1 her komutu ezer. Yeni bir değişiklik önce
   manuel modda denenir.
3. **Tek kod tabanı, iki arka uç.** Aynı düğümler hem Gazebo'da hem gerçek araçta çalışır;
   yalnızca en alt donanım katmanı değişir.
4. **Durumu şeffaf tutuyoruz.** Her oturum sonunda ekip içinde güncel durum paylaşılır.
