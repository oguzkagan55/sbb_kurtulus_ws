import os
import sys
import cv2
import numpy as np
import re
from ultralytics import YOLO

def load_templates(folder="tabela gorselerı ve adı"):
    templates = []
    # ORB algoritmasi resimlerdeki "Ozel Koseleri (Features)" bulur.
    orb = cv2.ORB_create(nfeatures=500)
    
    if not os.path.exists(folder):
        print(f"[-] HATA: '{folder}' klasoru bulunamadi!")
        return templates

    print(f"\n[BİLGİ] Sizin etiketlediginiz referans veri seti ({folder}) yukleniyor...")
    for img_name in os.listdir(folder):
        if not img_name.lower().endswith(('.png', '.jpg', '.jpeg')):
            continue
            
        img_path = os.path.join(folder, img_name)
        
        # Turkce karakterli yollari sorunsuz okumak icin
        with open(img_path, "rb") as f:
            chunk = f.read()
            chunk_arr = np.frombuffer(chunk, dtype=np.uint8)
            img = cv2.imdecode(chunk_arr, cv2.IMREAD_COLOR)
            
        if img is None:
            continue
            
        # Ismi hazirla ("DUR TABELASI.png" -> "DUR TABELASI")
        tabela_adi = os.path.splitext(img_name)[0]
        
        # Ozel noktalari (Features) cikart ve hafizaya al
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        kp, des = orb.detectAndCompute(gray, None)
        
        if des is not None:
            templates.append({
                "name": tabela_adi,
                "kp": kp,
                "des": des
            })
            
    print(f"[+] Veri Seti Yuklendi! Sizin verdiginiz {len(templates)} adet tabela beyne islendi.\n")
    return templates, orb

def match_roi_with_templates(roi, templates, orb):
    # Eger kamera tarafindan yakalanan kutu cok kucukse atla
    if roi.shape[0] < 20 or roi.shape[1] < 20:
        return None, 0
        
    gray_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    kp_roi, des_roi = orb.detectAndCompute(gray_roi, None)
    
    # Eger kutunun icinde belirgin bir sekil yoksa atla
    if des_roi is None or len(des_roi) < 5:
        return None, 0
        
    # Karsilastirici motor
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)
    
    best_match_name = None
    max_good_matches = 0
    
    for template in templates:
        des_template = template["des"]
        if des_template is None or len(des_template) < 5:
            continue
            
        try:
            # ROI (Kameradaki goruntu) ile Veri Setindeki gorseli kiyasla
            matches = bf.knnMatch(des_roi, des_template, k=2)
            good_matches = 0
            for m_n in matches:
                if len(m_n) == 2:
                    m, n = m_n
                    # Siki bir benzerlik orani (Sadece %75 uzeri benzerleri kabul et)
                    if m.distance < 0.75 * n.distance:
                        good_matches += 1
                        
            # Eger bu levha, su ana kadar baktigi levhalardan daha cok benziyorsa
            if good_matches > max_good_matches:
                max_good_matches = good_matches
                best_match_name = template["name"]
        except Exception:
            continue
            
    # Eger kameradaki sekil, sizin 23 resminize hic benzemiyorsa (skor < 4) bosver
    if max_good_matches < 4:
        return None, max_good_matches
        
    return best_match_name, max_good_matches

def main():
    target_port = None
    if len(sys.argv) > 1:
        try:
            target_port = int(sys.argv[1])
            print(f"[!] Kamera Portu manuel olarak {target_port} secildi.")
        except ValueError:
            print("Lutfen port numarasi olarak sayi girin (0, 1, 2).")

    # 1. VERI SETINI (Sizin 23 gorselinizi) YUKLE
    templates, orb_detector = load_templates()
    if not templates:
        print("Veri seti yuklenemedigi icin islem durduruldu.")
        return

    # 2. YOLO MODELINI (Kutu Bulucu) YUKLE
    print("[YOLO] Kutu Bulucu Model 'best.pt' yukleniyor...")
    try:
        model = YOLO("best.pt")
    except Exception as e:
        print(f"[-] HATA: best.pt yuklenemedi: {e}")
        return

    # 3. KAMERAYI BASLAT
    cap = None
    if target_port is not None:
        cap = cv2.VideoCapture(target_port)
        if not cap.isOpened() or not cap.read()[0]:
            print(f"[-] HATA: {target_port} numarali kamera acilamadi!")
            return
        print(f"\n[+] Kamera Port {target_port} uzerinde basariyla baslatildi!")
    else:
        for i in range(4):
            temp_cap = cv2.VideoCapture(i) 
            if temp_cap.isOpened():
                ret, _ = temp_cap.read()
                if ret:
                    cap = temp_cap
                    print(f"\n[+] Kamera Port {i} uzerinde basariyla baslatildi!")
                    break
            temp_cap.release()
        
    if cap is None:
        print("\n[-] HATA: Hicbir kamera acilamadi! USB kablosunu kontrol edin.")
        return

    print("\n[BİLGİ] Sistem Hazir! Kendi Veri Setiniz Devrede. Cikmak icin 'q' tusuna basin.\n")
    box_color = (0, 255, 255) 

    while True:
        ret, frame = cap.read()
        if not ret:
            print("\n[UYARI] Kameradan sinyal koptu (USB Hatasi). Otomatik yeniden baglaniliyor...")
            cap.release()
            cv2.waitKey(1000) # 1 saniye bekle
            if target_port is not None:
                cap = cv2.VideoCapture(target_port)
            else:
                cap = cv2.VideoCapture(0)
            continue # Donguye devam et, cokme!

        # 4. KUTULARI BULMA ASAMASI
        # Guven sinirini inanilmaz dusurduk (0.15) ki ekranda ne varsa yakalasin
        results = model(frame, conf=0.15, stream=True, verbose=False) 
        
        all_rois = [] # Bulunan tum supheli kutulari buraya toplayacagiz [(x1, y1, x2, y2), ...]
        
        for result in results:
            for box in result.boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                if (x2-x1) > 20 and (y2-y1) > 20: # Cok minik toz parcalarini atla
                    all_rois.append((x1, y1, x2, y2))
                
        # FALLBACK: Eger YOLO "Yaya Gecidi, Tunel" vs gibi tabelalari hic goremezse, biz kirmizi ucgen arariz!
        hsv_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask_red1 = cv2.inRange(hsv_frame, np.array([0, 70, 50]), np.array([10, 255, 255]))
        mask_red2 = cv2.inRange(hsv_frame, np.array([160, 70, 50]), np.array([180, 255, 255]))
        mask_red = cv2.bitwise_or(mask_red1, mask_red2)
        mask_blue = cv2.inRange(hsv_frame, np.array([100, 100, 50]), np.array([130, 255, 255]))
        
        for mask in [mask_red, mask_blue]:
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                if cv2.contourArea(cnt) > 1500: # Belli bir buyuklukteyse
                    x, y, w, h = cv2.boundingRect(cnt)
                    # YOLO zaten o bolgeyi bulmus mu kontrol et
                    already_found = False
                    for (yx1, yy1, yx2, yy2) in all_rois:
                        if not (x > yx2 or x+w < yx1 or y > yy2 or y+h < yy1):
                            already_found = True
                            break
                    if not already_found:
                        all_rois.append((x, y, x+w, y+h))

        # 5. EŞLEŞTİRME AŞAMASI (BEYİN)
        # Bulunan tum supheli kutulari SIZIN VERI SETINIZLE karsilastirir
        for (x1, y1, x2, y2) in all_rois:
            roi = frame[max(0, y1):y2, max(0, x1):x2]
            
            # ORB Algoritmasi, roi'yi sizin 23 resminizle tek tek dener
            best_match_name, match_score = match_roi_with_templates(roi, templates, orb_detector)
            
            # Eger sizin verdiginiz 23 resimden birine cok benziyorsa (Score > 4)
            if best_match_name:
                cv2.rectangle(frame, (x1, y1), (x2, y2), box_color, 4)
                
                # "_1", "_2" gibi otomatik eklenen dosya isimlerindeki sayilari temizle
                temiz_isim = re.sub(r'_\d+$', '', best_match_name)
                
                label = f"{temiz_isim}"
                (text_w, text_h), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
                
                cv2.rectangle(frame, (x1, y1 - text_h - 10), (x1 + text_w, y1), (0, 0, 0), -1)
                cv2.putText(frame, label, (x1, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.7, box_color, 2, cv2.LINE_AA)

        cv2.imshow("Robotaksi - Kusursuz Tabela Okuyucu (Ozel Veri Seti)", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    if cap: cap.release()
    cv2.destroyAllWindows()
    print("[BİLGİ] Sistem başarıyla kapatıldı.")

if __name__ == "__main__":
    main()
