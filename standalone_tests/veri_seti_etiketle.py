import os
import cv2
import numpy as np

def main():
    folder = "tabela gorselerı ve adı"
    if not os.path.exists(folder):
        print(f"[HATA] '{folder}' klasoru bulunamadi!")
        return

    images = os.listdir(folder)
    # Tüm resimleri (isimleri degismis olsa bile) tekrar isimlendirmek icin listele
    unlabeled_images = [img for img in images if img.lower().endswith(('.png', '.jpg', '.jpeg'))]
    
    if not unlabeled_images:
        print("[BILGI] Isimlendirilecek yeni görsel bulunamadi! Veri setiniz zaten hazir.")
        return

    print(f"\n[BASLIYORUZ] Toplam {len(unlabeled_images)} adet gorsel etiketlenecek.")
    print("Lutfen terminale tabelanin adini yazip ENTER'a basin.")
    print("Ornek: dur, yaya gecidi, saga donus, vb.")
    print("Cikmak icin 'q' yazip ENTER'a basabilirsiniz.\n")

    for img_name in unlabeled_images:
        img_path = os.path.join(folder, img_name)
        
        # Windows'ta Turkce karakter (ı, ö, ü) olan dosya yollarini okumak icin ozel yontem:
        with open(img_path, "rb") as f:
            chunk = f.read()
            chunk_arr = np.frombuffer(chunk, dtype=np.uint8)
            frame = cv2.imdecode(chunk_arr, cv2.IMREAD_COLOR)
            
        if frame is None:
            continue

        # Resmi goster
        cv2.imshow("Robotaksi - Veri Seti Etiketleme", frame)
        cv2.waitKey(1) # Ekrana cizilmesi icin kucuk bir bekleme

        # Kullanicidan terminal uzerinden ismi al
        yeni_isim = input(f"Bu tabelanin adi nedir? (Gorsel: {img_name}): ").strip()

        if yeni_isim.lower() == 'q':
            print("Islem iptal edildi.")
            break
            
        if yeni_isim == "":
            print("Isim bos birakilamaz, bu gorsel atlandi.")
            continue

        # Ismi formatla (Buyuk harf yap ve uzantiyi ekle)
        # Ornegin: "Saga donus" -> "SAGA DONUS.png"
        yeni_dosya_adi = f"{yeni_isim.upper()}.png"
        yeni_dosya_yolu = os.path.join(folder, yeni_dosya_adi)

        # Eger ayni isimden varsa (orn: DUR.png zaten varsa DUR_1.png yapalim)
        counter = 1
        while os.path.exists(yeni_dosya_yolu):
            yeni_dosya_adi = f"{yeni_isim.upper()}_{counter}.png"
            yeni_dosya_yolu = os.path.join(folder, yeni_dosya_adi)
            counter += 1

        # Yeniden adlandir
        os.rename(img_path, yeni_dosya_yolu)
        print(f"[BASARILI] Kaydedildi: {yeni_dosya_adi}\n")

    cv2.destroyAllWindows()
    print("[MUKEMMEL] Veri seti hazirligi tamamlandi!")

if __name__ == '__main__':
    main()
