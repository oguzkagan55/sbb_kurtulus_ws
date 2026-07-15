import cv2
import numpy as np

print("Kamera baslatiliyor... (Cikmak icin 'q' tusuna basin)")
print("NOT: Eger kamera acilmazsa, kodu 'cv2.VideoCapture(\"ornek_video.mp4\")' seklinde degistirip video uzerinden de test edebilirsiniz.")

def find_working_camera():
    for i in range(5):
        # Linux V4L2 API ile deniyoruz
        cap = cv2.VideoCapture(i, cv2.CAP_V4L2)
        if cap.isOpened():
            # C920 icin MJPEG formatini zorlayalim ki hizli calissin
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            
            ret, _ = cap.read()
            if ret:
                print(f"--> [BASARILI] Kamera ID={i} (V4L2) ile bulundu!")
                return cap
            cap.release()
    return None

cap = find_working_camera()

if cap is None:
    print("HATA: Bilgisayarinizda hicbir kamera tespit edilemedi!")
    print("Lutfen Windows Gizlilik Ayarlarindan (Kamera) 'Uygulamalarin kameraya erismesine izin ver' seceneginin acik oldugundan emin olun.")
    exit()

# Kus bakisi icin kaynak ve hedef noktalar (Kameranin acisina gore ayarlamak gerekebilir)
# Standart bir 640x480 webcam cozunurlugu varsayilmistir.
src_points = np.float32([[150, 240], [490, 240], [50, 480], [590, 480]])
dst_points = np.float32([[100, 0], [540, 0], [100, 480], [540, 480]])
matrix = cv2.getPerspectiveTransform(src_points, dst_points)

smoothed_lane_center = 320
alpha = 0.15 # Yumusatma (filtreleme) katsayisi. Kuculdukce cizgi daha pürüzsüz hareket eder.

while True:
    ret, frame = cap.read()
    if not ret:
        print("Kamera verisi okunamadi veya video bitti.")
        break
    
    # Boyutu standartlastir
    frame = cv2.resize(frame, (640, 480))
    
    # 1. Kus Bakisi (Warp) Donusumu
    birds_eye = cv2.warpPerspective(frame, matrix, (640, 480))
    
    # 2. Siyah-Beyaz Eşikleme (Renk algılaması tamamen çıkarıldı)
    gray = cv2.cvtColor(birds_eye, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    
    # 160 üzeri parlaklığı (şeritleri) beyaz, gerisini siyah yap
    _, mask_white = cv2.threshold(blur, 160, 255, cv2.THRESH_BINARY)
    
    # GURULTU TEMIZLEME: Ufak tefek beyaz noktalari yok et (Morfolojik Acma)
    kernel = np.ones((5, 5), np.uint8)
    mask_white = cv2.morphologyEx(mask_white, cv2.MORPH_OPEN, kernel)
    
    # Gorsellestirme
    output = birds_eye.copy()
    
    # Gorsellik amaciyla şeritleri ciz (Mantik icin asagida histogram kullanacagiz)
    contours_w, _ = cv2.findContours(mask_white, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
    for cnt in contours_w:
        if cv2.contourArea(cnt) > 200:
            M = cv2.moments(cnt)
            if M['m00'] > 0:
                cx = int(M['m10']/M['m00'])
                if cx < 320:
                    cv2.drawContours(output, [cnt], -1, (0, 0, 255), 3) # Sol kirmizi
                else:
                    cv2.drawContours(output, [cnt], -1, (255, 0, 0), 3) # Sag mavi

    # YONLENDIRME VE DIREKSIYON MANTIGI (Histogram Yontemi - Iki Serit Arasini Ortalama)
    # Kus bakisi goruntunun alt yarisindaki beyaz piksellerin yogunlugunu hesapla
    bottom_half = mask_white[240:480, :]
    histogram = np.sum(bottom_half, axis=0)
    
    midpoint = 320 # Ekranin ortasi
    left_x_base = None
    right_x_base = None
    
    # Aracin tam altindaki (merkezdeki) alani gormezden gel ki ayni cizgiyi hem sag hem sol sanmasin
    histogram[290:350] = 0
    
    # Sol ve sag taraftaki en kalin / en yogun beyaz cizgiyi bul
    if np.max(histogram[:midpoint]) > 1000: # Belli bir kalinligin uzerindeyse (gurultu degilse)
        left_x_base = np.argmax(histogram[:midpoint])
        
    if np.max(histogram[midpoint:]) > 1000:
        right_x_base = np.argmax(histogram[midpoint:]) + midpoint
        
    car_center = 320
    raw_lane_center = car_center
    
    # Gercek serit merkezini hesapla
    if left_x_base is not None and right_x_base is not None:
        raw_lane_center = (left_x_base + right_x_base) // 2
        cv2.line(output, (left_x_base, 0), (left_x_base, 480), (255, 0, 0), 8)
        cv2.line(output, (right_x_base, 0), (right_x_base, 480), (255, 0, 0), 8)
    elif left_x_base is not None:
        raw_lane_center = left_x_base + 170 # Sag serit koptuysa, solu referans al
        cv2.line(output, (left_x_base, 0), (left_x_base, 480), (255, 0, 0), 8)
    elif right_x_base is not None:
        raw_lane_center = right_x_base - 170 # Sol serit koptuysa, sagi referans al
        cv2.line(output, (right_x_base, 0), (right_x_base, 480), (255, 0, 0), 8)
    else:
        raw_lane_center = smoothed_lane_center # Iki serit de yoksa son konumu koru
        
    # FILTRELEME: Titremeleri ve ziplamalari onlemek icin EMA (Exponential Moving Average) uygula
    smoothed_lane_center = int(alpha * raw_lane_center + (1 - alpha) * smoothed_lane_center)
    lane_center = smoothed_lane_center
        
    error = lane_center - car_center
    
    # Hata miktarina gore karar ver
    if left_x_base is None and right_x_base is None:
        text = "SERIT BULUNAMADI!"
        color = (0, 0, 255) # Kirmizi
    elif abs(error) < 25:
        text = "MERKEZDESIN (DUZ GIT)"
        color = (0, 255, 0) # Yesil
    elif error > 0:
        text = f"SAGA KIR ({error}px)"
        color = (0, 255, 255) # Sari
    else:
        text = f"SOLA KIR ({abs(error)}px)"
        color = (0, 165, 255) # Turuncu

    # Ekrana cizdirme
    # Arac ekseni (merkez noktasi kirmizi kalin cubuk)
    cv2.line(output, (car_center, 0), (car_center, 480), (0, 0, 255), 4)
    
    # Gidilmesi gereken hedef nokta
    cv2.circle(output, (lane_center, 400), 15, color, -1)
    cv2.line(output, (car_center, 400), (lane_center, 400), color, 4)
    
    cv2.putText(output, text, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.2, color, 3)
    cv2.putText(frame, text, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.2, color, 3)
    
    # Ekrana bas
    cv2.imshow("1 - Gercek Kamera (Ham Goruntu)", frame)
    cv2.imshow("2 - Kus Bakisi ve Serit Algilama", output)
    
    # q tusuna basildiysa cik
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
