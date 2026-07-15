#!/usr/bin/env python3
import cv2
import numpy as np
import time

print("Yapay Zeka on-hazirlik yapiliyor...")

try:
    import Jetson.GPIO as GPIO
    GPIO_AVAILABLE = True
except ImportError:
    GPIO_AVAILABLE = False
    print("WARNING: Jetson.GPIO kutuphanesi bulunamadi! Sahte modda calisiyor.")

# Pin Tanimlamalari (Board Numaralari)
PIN_WAKEUP = 35
PIN_PARK = 29
PIN_LEFT = 33
PIN_RIGHT = 31
PIN_STOP = 37  # Yeni atanan Dur pini

# GPIO Baslangic Ayarlari
if GPIO_AVAILABLE:
    GPIO.setmode(GPIO.BOARD)
    GPIO.setwarnings(False)
    GPIO.setup([PIN_WAKEUP, PIN_PARK, PIN_LEFT, PIN_RIGHT, PIN_STOP], GPIO.OUT)
    
    # Baslangic
    GPIO.output(PIN_PARK, GPIO.LOW)
    GPIO.output(PIN_LEFT, GPIO.LOW)
    GPIO.output(PIN_RIGHT, GPIO.LOW)
    GPIO.output(PIN_STOP, GPIO.LOW)
    GPIO.output(PIN_WAKEUP, GPIO.HIGH) # Uyandirma aninda 1 oldu!
    print("Motor Uyandirma (Pin 35) HIGH yapildi.")

# SIFT Tanimlayici (Resimlerdeki kose ve karakteristikleri bulur)
sift = cv2.SIFT_create()

# Sablon veritabani
templates = {
    'DURAK': {'path': 'standalone_tests/templates/durak.png', 'pin': PIN_PARK, 'color': (0, 255, 0), 'desc': 'DURAK (PIN 29)'}, # Yesil (BGR formati)
    'DUR': {'path': 'standalone_tests/templates/dur.png', 'pin': PIN_STOP, 'color': (0, 0, 255), 'desc': 'DUR (PIN 37)'}, # Kirmizi
    'SOLA_DON': {'path': 'standalone_tests/templates/sol.png', 'pin': PIN_LEFT, 'color': (0, 255, 255), 'desc': 'SOLA DON (PIN 33)'}, # Sari
    'SAGA_DON': {'path': 'standalone_tests/templates/sag.png', 'pin': PIN_RIGHT, 'color': (255, 0, 0), 'desc': 'SAGA DON (PIN 31)'} # Mavi
}

# Referans resimleri analiz et
for name, data in templates.items():
    img = cv2.imread(data['path'], cv2.IMREAD_GRAYSCALE)
    if img is None:
        print(f"HATA: {data['path']} bulunamadi!")
        exit(1)
    # Performans icin boyut kucultme
    img = cv2.resize(img, (200, 200))
    kp, des = sift.detectAndCompute(img, None)
    data['img'] = img
    data['kp'] = kp
    data['des'] = des
    print(f"[*] {name} sablonu yuklendi. (Oznitelik: {len(kp)})")

# Hizli eslestirici
index_params = dict(algorithm=1, trees=5) # FLANN_INDEX_KDTREE
search_params = dict(checks=50)
flann = cv2.FlannBasedMatcher(index_params, search_params)

MIN_MATCH_COUNT = 18 # Minimum guvenilirlik esigi

cap = cv2.VideoCapture(0)
last_state = "DUZ_DEVAM_ET"
print("------------------------------------------")
print("Kamera acildi! Tabelalari kameraya gosterin.")
print("Kapatmak icin 'q' tusuna basin.")
print("------------------------------------------")

while cap.isOpened():
    ret, frame = cap.read()
    if not ret:
        break
        
    gray_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    kp_frame, des_frame = sift.detectAndCompute(gray_frame, None)
    
    best_match_name = None
    best_match_count = 0
    best_match_pts = None
    
    if des_frame is not None and len(des_frame) > 10:
        for name, data in templates.items():
            if len(data['des']) < 2 or len(des_frame) < 2:
                continue
                
            matches = flann.knnMatch(data['des'], des_frame, k=2)
            good_matches = []
            for m_n in matches:
                if len(m_n) != 2: continue
                m, n = m_n
                # Esneklik artirildi (0.7 -> 0.85) cizimlerin kosesi az oldugu icin
                if m.distance < 0.85 * n.distance:
                    good_matches.append(m)
            
            # Esik degeri 6'dan 10'a cikarildi (Yanlis tabelalarin birbirine karismasini engellemek icin)
            if len(good_matches) > 10 and len(good_matches) > best_match_count:
                # Perspektif ve Rotasyon kontrolu (Sag ve Sol ok karismamasi icin)
                src_pts = np.float32([data['kp'][m.queryIdx].pt for m in good_matches]).reshape(-1, 1, 2)
                dst_pts = np.float32([kp_frame[m.trainIdx].pt for m in good_matches]).reshape(-1, 1, 2)
                
                # RANSAC hassasiyeti artirildi (5.0 -> 3.0) kutunun titremesini azaltmak icin
                M, mask = cv2.findHomography(src_pts, dst_pts, cv2.RANSAC, 3.0)
                if M is not None:
                    # Determinant 0'dan kucukse bu goruntu ayna yansimasidir (yani ok yonu terstir, engelle)
                    det = M[0,0]*M[1,1] - M[0,1]*M[1,0]
                    if det > 0.1: 
                        best_match_count = len(good_matches)
                        best_match_name = name
                        
                        h, w = data['img'].shape
                        pts = np.float32([[0, 0], [0, h-1], [w-1, h-1], [w-1, 0]]).reshape(-1, 1, 2)
                        best_match_pts = cv2.perspectiveTransform(pts, M)
    
    if best_match_name is not None:
        data = templates[best_match_name]
        
        # Tabelanin etrafina sari kare (Bounding Box) ciz
        if best_match_pts is not None:
            x, y, w, h = cv2.boundingRect(np.int32(best_match_pts))
            
            # EMA (Ustel Hareketli Ortalama) Filtresi ile titremeyi yumusat
            if last_state != best_match_name or not hasattr(cv2, 'smooth_box'):
                cv2.smooth_box = [x, y, w, h]
            else:
                alpha = 0.2 # Yumusatma hizi (Ne kadar kucukse o kadar stabil ama yavas takip eder)
                cv2.smooth_box[0] = int(alpha * x + (1 - alpha) * cv2.smooth_box[0])
                cv2.smooth_box[1] = int(alpha * y + (1 - alpha) * cv2.smooth_box[1])
                cv2.smooth_box[2] = int(alpha * w + (1 - alpha) * cv2.smooth_box[2])
                cv2.smooth_box[3] = int(alpha * h + (1 - alpha) * cv2.smooth_box[3])
                
            sx, sy, sw, sh = cv2.smooth_box
            cv2.rectangle(frame, (sx, sy), (sx + sw, sy + sh), (0, 255, 255), 4)
            cv2.putText(frame, data['desc'], (sx, sy - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
            
        # Fiziksel Pini 1 (HIGH) yap (Sadece o anki pin HIGH, digerleri LOW)
        if GPIO_AVAILABLE:
            GPIO.output(PIN_PARK, GPIO.HIGH if data['pin'] == PIN_PARK else GPIO.LOW)
            GPIO.output(PIN_STOP, GPIO.HIGH if data['pin'] == PIN_STOP else GPIO.LOW)
            GPIO.output(PIN_LEFT, GPIO.HIGH if data['pin'] == PIN_LEFT else GPIO.LOW)
            GPIO.output(PIN_RIGHT, GPIO.HIGH if data['pin'] == PIN_RIGHT else GPIO.LOW)
        
        # Sadece durum degistiginde terminale yazdir (Terminali spamlama)
        if last_state != best_match_name:
            print(f"[{time.strftime('%H:%M:%S')}] ALGILANDI: {best_match_name} -> PIN {data['pin']} AKTIF (Elesme: {best_match_count})")
            last_state = best_match_name
            
    else:
        # Ekranda tabela yoksa tum pinleri kapat
        if GPIO_AVAILABLE:
            GPIO.output(PIN_PARK, GPIO.LOW)
            GPIO.output(PIN_STOP, GPIO.LOW)
            GPIO.output(PIN_LEFT, GPIO.LOW)
            GPIO.output(PIN_RIGHT, GPIO.LOW)
            
        cv2.putText(frame, "Tabela Bekleniyor... (DUZ DEVAM ET)", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        
        if last_state != "DUZ_DEVAM_ET":
            print(f"[{time.strftime('%H:%M:%S')}] TABELA YOK -> DUZ DEVAM ET")
            last_state = "DUZ_DEVAM_ET"
        
    cv2.imshow('Tabela -> GPIO Test Ekrani', frame)
    
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

print("Kapatiliyor... Pinler sifirlandi.")
if GPIO_AVAILABLE:
    GPIO.cleanup()
cap.release()
cv2.destroyAllWindows()
