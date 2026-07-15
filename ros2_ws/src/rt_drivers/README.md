# rt_drivers

**Boş kabuk paket.** Yalnızca `CMakeLists.txt` + `package.xml` var, hiç kod yok. Gerçek sensör
sürücüleri (kamera, lidar) şu an bu paketin İÇİNDE değil — `sensors.launch.py`/
`test_video.launch.py` doğrudan stok `usb_cam`/`rplidar_ros` paketlerini başlatıyor.

Bu paket ya (a) ileride gerçek sensör sürücü sarmalayıcıları/kalibrasyon araçları için yer
tutucu olarak bırakılabilir, ya da (b) hiç kullanılmayacaksa `ros2_ws/src`'ten silinebilir. Şu an
için dokunulmadı — `SISTEM_MIMARISI.md`'deki paket tablosunda "sensör sürücüleri" sorumluluğu
altında referans veriliyor, ama fiili sürücü başlatma launch dosyalarında yapılıyor.
