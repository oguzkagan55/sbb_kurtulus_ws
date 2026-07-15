import cv2
import numpy as np

def detect_shape(contour):
    perimeter = cv2.arcLength(contour, True)
    # Douglas-Peucker algoritmasi ile kenar yumusatma
    approx = cv2.approxPolyDP(contour, 0.04 * perimeter, True)
    vertices = len(approx)
    
    area = cv2.contourArea(contour)
    if perimeter == 0: return "Bilinmeyen", vertices
    circularity = 4 * np.pi * (area / (perimeter * perimeter))
    
    if vertices == 4:
        return "Kare/Dikdortgen", vertices
    elif vertices == 8:
        return "Sekizgen", vertices
    elif vertices > 5 and circularity > 0.75:
        return "Daire", vertices
    else:
        return "Bilinmeyen", vertices

def get_arrow_direction(frame_roi):
    # Ok isaretinin (Beyaz rengin) nereye baktigini bulmak icin Mavi Daire icindeki bolgeyi (ROI) analiz edelim.
    hsv_roi = cv2.cvtColor(frame_roi, cv2.COLOR_BGR2HSV)
    # Beyaz rengin HSV karsiligi (Dusuk doygunluk, yuksek parlaklik)
    lower_white = np.array([0, 0, 150])
    upper_white = np.array([180, 50, 255])
    mask_white = cv2.inRange(hsv_roi, lower_white, upper_white)
    
    # Beyaz piksellerin Agirlik Merkezini (Center of Mass) hesapla
    M = cv2.moments(mask_white)
    if M["m00"] != 0:
        cX = int(M["m10"] / M["m00"])
        width = frame_roi.shape[1]
        
        # Eger beyaz piksellerin (Okun ucu) yogunlugu resmin SAG tarafina daha yakinsa SAGA DONUS, SOL tarafindaysa SOLA DONUS'tur.
        if cX > (width / 2) + 5:
            return "SAGA DONUS"
        elif cX < (width / 2) - 5:
            return "SOLA DONUS"
            
    # Eger tam ortadaysa standart mavi levha olarak kalir
    return "MECBURI YON"

import sys

def main():
    print("TEKNOFEST KGM Standartlarinda Levha Okuyucu Baslatiliyor...")
    print("Su 4 levha algilanacaktir:")
    print(" 1. DUR (Kirmizi, Sekizgen)")
    print(" 2. DURAK (Mavi, Kare)")
    print(" 3. SAGA DONUS (Mavi, Daire)")
    print(" 4. SOLA DONUS (Mavi, Daire)")
    print("\nCikmak icin OpenCV ekraninda 'q' tusuna basin.")
    
    target_port = None
    if len(sys.argv) > 1:
        target_port = int(sys.argv[1])
        print(f"\n[!] Kullanici tarafindan Kamera Portu manuel olarak {target_port} secildi.")

    cap = None
    if target_port is not None:
        cap = cv2.VideoCapture(target_port, cv2.CAP_DSHOW)
        if not cap.isOpened() or not cap.read()[0]:
            print(f"[-] HATA: {target_port} numarali kamera acilamadi!")
            return
        print(f"\n[+] Logitech Kamera Port {target_port} uzerinde basariyla baslatildi!")
    else:
        # C920 gibi harici USB kameralar veya yukledigimiz RealSense suruculeri 0. portu isgal edebilir.
        # Bu yuzden calisan ilk kamerayi otomatik bulmak icin 0'dan 3'e kadar tarama yapiyoruz:
        for i in range(4):
            # Logitech C920 icin Windows uzerinde en saglikli calisan kutuphane backend'i CAP_DSHOW'dur.
            temp_cap = cv2.VideoCapture(i, cv2.CAP_DSHOW) 
            if temp_cap.isOpened():
                ret, _ = temp_cap.read()
                if ret:
                    cap = temp_cap
                    print(f"\n[+] Kamera Port {i} uzerinde basariyla baslatildi!")
                    print("NOT: Eger acilan kamera dogru degilse, komutun sonuna 1 veya 2 yazarak portu zorlayabilirsiniz.")
                    print("Ornek: python standalone_tests/test_traffic_signs.py 1")
                    break
            temp_cap.release()
        
    if cap is None:
        print("\n[-] HATA: Hicbir kamera acilamadi!")
        print("Lutfen C920 kameranizi baska bir uygulamanin (Zoom, Teams, Kamera Uygulamasi vb.) acik tutmadigindan emin olun.")
        return

    while True:
        ret, frame = cap.read()
        if not ret: break
            
        blurred = cv2.GaussianBlur(frame, (5, 5), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        
        # --- KIRMIZI MASKESİ ---
        mask_red1 = cv2.inRange(hsv, np.array([0, 100, 100]), np.array([10, 255, 255]))
        mask_red2 = cv2.inRange(hsv, np.array([160, 100, 100]), np.array([180, 255, 255]))
        mask_red = cv2.bitwise_or(mask_red1, mask_red2)
        
        # --- MAVİ MASKESİ ---
        mask_blue = cv2.inRange(hsv, np.array([100, 100, 100]), np.array([130, 255, 255]))
        
        masks = [("KIRMIZI", mask_red), ("MAVI", mask_blue)]
        
        # Kullanicinin istedigi gibi SARI renk (BGR formatinda 0, 255, 255)
        box_color = (0, 255, 255) 
        
        for color_name, mask in masks:
            # Parazit temizligi
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            for cnt in contours:
                # 1500 Pikselden buyuk sekilleri dikkate al
                if cv2.contourArea(cnt) > 1500: 
                    shape_name, _ = detect_shape(cnt)
                    sign_label = None
                    x, y, w, h = cv2.boundingRect(cnt)
                    
                    # TÜRKIYE STANDARTLARI (DUR, DURAK, SAGA, SOLA)
                    if color_name == "KIRMIZI" and shape_name == "Sekizgen":
                        sign_label = "DUR TABELASI"
                    elif color_name == "MAVI":
                        if shape_name == "Kare/Dikdortgen":
                            sign_label = "DURAK TABELASI"
                        elif shape_name == "Daire":
                            # Mavi Daire ise (Saga donus mu Sola donus mu?)
                            roi = frame[max(0, y):y+h, max(0, x):x+w]
                            if roi.size > 0:
                                sign_label = get_arrow_direction(roi) + " TABELASI"
                            
                    # Levha bulunduysa Sarı Kutu icerisine al
                    if sign_label:
                        cv2.rectangle(frame, (x, y), (x+w, y+h), box_color, 4) # 4 kalinliginda ciz
                        
                        # Sari yazinin altina siyah arka plan atalim ki cok parlak isiklarda bile net okunsun
                        (text_w, text_h), _ = cv2.getTextSize(sign_label, cv2.FONT_HERSHEY_SIMPLEX, 0.8, 2)
                        cv2.rectangle(frame, (x, y - text_h - 10), (x + text_w, y), (0, 0, 0), -1)
                        
                        # Kutunun tam ustune Tabelanin Adini Sari harflerle yaz
                        cv2.putText(frame, sign_label, (x, y - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.8, box_color, 2, cv2.LINE_AA)

        cv2.imshow("Robotaksi - KGM Levha Okuyucu", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'): break
            
    cap.release()
    cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
