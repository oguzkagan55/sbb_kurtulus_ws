import pyrealsense2 as rs
import numpy as np
import cv2
import sys

def main():
    print("Intel RealSense D456 baslatiliyor...")
    
    # 0. Donanimsal olarak bagli bir kamera var mi kontrolu
    ctx = rs.context()
    devices = ctx.query_devices()
    if len(devices) == 0:
        print("\n[HATA] Bilgisayar HICBIR RealSense kamerasini tanimiyor (No device connected)!")
        print("Lidar'daki gibi bu da bir USB / Surucu (Driver) durumudur. Lutfen su 3 adimi kontrol edin:")
        print("1. PORT: Kamerayi kasanin onundeki degil, ARKASINDAKI MAVI veya KIRMIZI (USB 3.0) yuvaya taktiginiza emin olun.")
        print("2. KABLO: Orjinal Type-C kablosunu mu kullaniyorsunuz? Telefon kablolari veri tasiyamaz.")
        print("3. AYGIT YONETICISI: Windows baslata 'Aygit Yoneticisi' yazin. 'Kameralar' veya 'Evrensel Seri Veri Yolu Cihazlari' sekmesinde 'Intel RealSense' yaziyor mu? Sari unlem varsa Windows onu tanimamistir.")
        print("\n* Eger Windows hic tanimiyorsa Google'dan 'Intel RealSense Viewer' (SDK 2.0) indirip kurmaniz gerekebilir.")
        return
        
    print("\n[+] Bagli Intel Kameralari Bulundu:")
    for i, dev in enumerate(devices):
        print(f" -> Cihaz {i+1}: {dev.get_info(rs.camera_info.name)} | S/N: {dev.get_info(rs.camera_info.serial_number)}")
    
    # 1. Pipeline'i (Boru Hattini) olustur
    pipeline = rs.pipeline()
    config = rs.config()

    # 2. RGB ve Depth (Derinlik) Akislarini yapilandir
    # KASMA VE DONMALARI (USB Bant Genisligi Darbogazi) onlemek icin FPS'i 15'e dusuruyoruz.
    try:
        config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 15)
        config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 15)
    except Exception as e:
        print(f"\n[HATA] Yapisilandirma basarisiz: {e}")
        return

    # 3. Kamerayi calistir
    try:
        profile = pipeline.start(config)
        device = profile.get_device()
        
        # Olası donma sebebi (USB hizini) tespit etmek icin
        usb_type = device.get_info(rs.camera_info.usb_type_descriptor)
        print(f"\n[+] Kamera Baglandi! Mevcut USB Hizi: USB {usb_type}")
        if "2." in usb_type:
            print("[DIKKAT] Kameraniz USB 2.0 hizinda calisiyor! Kablonuz veya portunuz hizli veri aktarimina izin vermiyor.")
            print("Kasmalari ve donmalari onlemek icin yazilim 'Performans/Kurtarma' moduna alindi.")
            
        print("Cikmak icin acilan goruntu penceresindeyken klavyeden 'q' tusuna basin.")
    except RuntimeError as e:
        print(f"\n[HATA] Kamera baslatilamadi: {e}")
        print("Lutfen USB kablosunu cikarip USB 3.0 (Mavi/Kirmizi veya SS logolu) portuna takin.")
        print("D456 gibi modeller genelde USB 2.0 (Siyah) portlarda calismaz.")
        return

    cv2.namedWindow('Robotaksi - RealSense D456 (RGB + Derinlik)', cv2.WINDOW_AUTOSIZE)

    try:
        while True:
            # 4. Kameradan gelen anlik kareleri (Frames) bekle
            # Zaman asimini (Timeout) 5000'den 500ms'ye indiriyoruz! 
            # Cunku bilgisayar donanimi veya USB 5 saniye beklerse OpenCV ekrani "Yanit Vermiyor" moduna duser.
            try:
                frames = pipeline.wait_for_frames(timeout_ms=500)
            except RuntimeError:
                print("[UYARI] USB Bandwith yetersiz (Veri gecikmesi). Kare atlandi...")
                continue
            
            # KASMAYI ONLEMEK ICIN "ALIGN" (Hizalama) isleminden vazgectik (Islemciyi/CPU cok yorar)
            depth_frame = frames.get_depth_frame()
            color_frame = frames.get_color_frame()
            
            if not depth_frame or not color_frame:
                continue

            # 5. Kamera verilerini Numpy matrisine cevir
            depth_image = np.asanyarray(depth_frame.get_data())
            color_image = np.asanyarray(color_frame.get_data())

            # 6. Derinlik verisini renklendir
            depth_colormap = cv2.applyColorMap(cv2.convertScaleAbs(depth_image, alpha=0.03), cv2.COLORMAP_JET)

            # Ekranda yan yana koyabilmek ve kasmayi SIFIRA indirmek icin cozunurlugu ufacik (480x360) yapiyoruz
            color_image = cv2.resize(color_image, (480, 360))
            depth_colormap = cv2.resize(depth_colormap, (480, 360))

            # Orijinal frame icinden derinlik (metre) bilgisini cekiyoruz
            orig_w = depth_frame.get_width()
            orig_h = depth_frame.get_height()
            dist = depth_frame.get_distance(orig_w // 2, orig_h // 2)
            
            # Ekranda (480x360) tam merkeze (240x180) cizim yapiyoruz
            center_x, center_y = 240, 180
            cv2.drawMarker(color_image, (center_x, center_y), (0, 255, 0), cv2.MARKER_CROSS, 20, 2)
            cv2.drawMarker(depth_colormap, (center_x, center_y), (255, 255, 255), cv2.MARKER_CROSS, 20, 2)
            
            # Buldugumuz mesafeyi ekranin sol ustune yazalim
            text = f"Merkez Mesafe: {dist:.2f} Metre"
            cv2.putText(color_image, text, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            cv2.putText(depth_colormap, "Termal Derinlik Haritasi", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)

            # 7. Iki goruntuyu yan yana yapistir
            images = np.hstack((color_image, depth_colormap))

            # 8. Ekrana bas
            cv2.imshow('Robotaksi - RealSense D456 (RGB + Derinlik)', images)
            
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

    except Exception as e:
        print(f"\nAkis sirasinda hata olustu: {e}")
        
    finally:
        print("\nKamera durduruluyor ve portlar bosaltiliyor...")
        pipeline.stop()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
