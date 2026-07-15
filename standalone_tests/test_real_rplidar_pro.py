import cv2
import numpy as np
import math
import sys
import serial.tools.list_ports

try:
    from rplidar import RPLidar
except ImportError:
    print("HATA: 'rplidar-roboticia' kurulu degil.")
    sys.exit(1)

def find_rplidar_port():
    ports = serial.tools.list_ports.comports()
    for port, _, _ in sorted(ports):
        for baud in [115200, 256000]:
            try:
                lidar = RPLidar(port, baudrate=baud, timeout=2)
                info = lidar.get_info()
                lidar.stop()
                lidar.disconnect()
                return port, baud
            except Exception:
                pass
    return None, None

def get_color_for_distance(dist_mm):
    # Mesafe renklendirmesi (BGR formatinda):
    # 0 - 1 Metre : Kirmizi (Tehlikeli)
    # 1 - 3 Metre : Sari (Orta)
    # 3 Metre ustu: Yesil (Guvenli)
    if dist_mm < 1000:
        return (0, 0, 255) # OpenCV'de renkler BGR'dir (Blue, Green, Red)
    elif dist_mm < 3000:
        return (0, 255, 255) 
    else:
        return (0, 255, 0)

def main():
    port, baud = find_rplidar_port()
    
    if len(sys.argv) > 1:
        port = sys.argv[1]
        baud = 115200
        if len(sys.argv) > 2:
            baud = int(sys.argv[2])
            
    if port is None:
        print("\n[-] HATA: Lidar bulunamadi. Aygit yoneticisinden portu kontrol edin.")
        return
        
    print(f"\n[+] {port} ({baud} baud) uzerinden Profesyonel Radar baslatiliyor...")
    print("Cikmak icin OpenCV ekranindayken 'q' tusuna basin.")
    
    lidar = RPLidar(port, baudrate=baud)
    
    WINDOW_SIZE = 800
    MAX_DISTANCE_MM = 6000.0 # 6 Metre maksimum menzil gosterimi
    CENTER = (WINDOW_SIZE // 2, WINDOW_SIZE // 2)
    
    cv2.namedWindow("Robotaksi - Lidar Radari (PRO)", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Robotaksi - Lidar Radari (PRO)", WINDOW_SIZE, WINDOW_SIZE)
    
    # Ana cizim tuvali (Siyah)
    canvas = np.zeros((WINDOW_SIZE, WINDOW_SIZE, 3), dtype=np.uint8)
    
    try:
        for scan in lidar.iter_scans(max_buf_meas=500):
            # 1. RADAR IZI EFEKTI (Fading Trail)
            # Her donuste ekrani %25 oraninda siyaha boyayarak eski noktalarin yavasca silinmesini (iz birakmasini) sagliyoruz
            fade = np.zeros((WINDOW_SIZE, WINDOW_SIZE, 3), dtype=np.uint8)
            cv2.addWeighted(canvas, 0.75, fade, 0.25, 0, canvas)
            
            # 2. ARAZİ REFERANSLARINI CİZ
            # 1m, 3m ve 5m mesafe halkalari
            r_1m = int((1000 / MAX_DISTANCE_MM) * (WINDOW_SIZE / 2))
            r_3m = int((3000 / MAX_DISTANCE_MM) * (WINDOW_SIZE / 2))
            r_5m = int((5000 / MAX_DISTANCE_MM) * (WINDOW_SIZE / 2))
            cv2.circle(canvas, CENTER, r_1m, (40, 40, 40), 1)
            cv2.circle(canvas, CENTER, r_3m, (40, 40, 40), 1)
            cv2.circle(canvas, CENTER, r_5m, (40, 40, 40), 1)
            
            # Aracin kendisi (Merkezde ufak bir kutu)
            cv2.rectangle(canvas, (CENTER[0]-10, CENTER[1]-20), (CENTER[0]+10, CENTER[1]+20), (255, 0, 0), -1)
            cv2.putText(canvas, "ARAC", (CENTER[0]-18, CENTER[1]+35), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255,255,255), 1)
            
            # 3. ACIL FREN (E-STOP) ALANINI CİZ
            # Aracin tam onu (Örn: 2 metre ileri, 1.5 metre genislik)
            safety_box_w = int((1500 / MAX_DISTANCE_MM) * (WINDOW_SIZE / 2))
            safety_box_h = int((2000 / MAX_DISTANCE_MM) * (WINDOW_SIZE / 2))
            
            top_left = (CENTER[0] - safety_box_w // 2, CENTER[1] - safety_box_h)
            bottom_right = (CENTER[0] + safety_box_w // 2, CENTER[1])
            
            cv2.rectangle(canvas, top_left, bottom_right, (0, 0, 150), 2)
            cv2.putText(canvas, "FREN ALANI", (top_left[0], top_left[1]-5), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0,0,150), 1)

            danger = False

            # 4. LAZER NOKTALARINI ISLE
            for _, angle, distance in scan:
                if 0 < distance < MAX_DISTANCE_MM:
                    # Lidar'da 0 derece cihaz onudur.
                    # OpenCV'de matematiksel (0,0) sol ust kosedir. X saga, Y asagiya artar.
                    rad = math.radians(angle)
                    
                    # -90 derece offset veriyoruz ki Lidar'in donanimsal "onu", ekranin "ust kismina" denk gelsin
                    x_c = distance * math.cos(rad - math.pi/2)
                    y_c = distance * math.sin(rad - math.pi/2)
                    
                    # Piksel koordinatlarina cevir
                    px = int(CENTER[0] + (x_c / MAX_DISTANCE_MM) * (WINDOW_SIZE / 2))
                    py = int(CENTER[1] + (y_c / MAX_DISTANCE_MM) * (WINDOW_SIZE / 2))
                    
                    # Eger nokta (engel), "Fren Alani" kutusunun icindeyse Acil Durum moduna gec!
                    if top_left[0] < px < bottom_right[0] and top_left[1] < py < bottom_right[1]:
                        danger = True
                        
                    # Noktayi mesafesine uygun renkle ciz
                    color = get_color_for_distance(distance)
                    cv2.circle(canvas, (px, py), 3, color, -1)
            
            # 5. EKRAN BILGILENDIRMELERI
            if danger:
                # Kirmizi dev yazi ve cerceve
                cv2.putText(canvas, "!!! ACIL FREN (ENGEL VAR) !!!", (15, 45), cv2.FONT_HERSHEY_DUPLEX, 1.2, (0, 0, 255), 2)
                cv2.rectangle(canvas, (0, 0), (WINDOW_SIZE, WINDOW_SIZE), (0, 0, 255), 10)
            else:
                cv2.putText(canvas, "Yol Acik - Otonom Seyir", (15, 45), cv2.FONT_HERSHEY_DUPLEX, 1.0, (0, 255, 0), 2)

            # Saniyedeki Guncelleme (Render)
            cv2.imshow("Robotaksi - Lidar Radari (PRO)", canvas)
            
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
                
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"\nHata Olustu: {e}")
    finally:
        print("\nLidar durduruluyor...")
        lidar.stop()
        lidar.stop_motor()
        lidar.disconnect()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
