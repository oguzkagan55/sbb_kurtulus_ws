import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import time
import sys

def euclidean_distance(p1, p2):
    return np.sqrt((p1[0]-p2[0])**2 + (p1[1]-p2[1])**2)

def simple_clustering(points, threshold):
    """Lidar noktalarini birbirine olan uzakliklarina gore gruplar (kumeler)."""
    clusters = []
    visited = set()
    
    for i, p in enumerate(points):
        if i in visited:
            continue
        
        # Yeni bir kume baslat
        current_cluster = [p]
        visited.add(i)
        
        # Bu noktaya yakin olan tum noktalari bul (Komsuluk)
        for j, other_p in enumerate(points):
            if j not in visited and euclidean_distance(p, other_p) < threshold:
                current_cluster.append(other_p)
                visited.add(j)
                
        clusters.append(current_cluster)
        
    return clusters

def main():
    print("Lidar Engel Algilama Simülasyonu Basliyor...")
    print("Araca dogru yaklasan bir engel (yaya/arac) simule ediliyor.")
    print("Ekrani kapatmak icin grafik penceresini kapatiniz.")
    
    plt.figure(figsize=(8, 10))
    plt.ion() # Interaktif animasyon modu
    
    for step in range(120):
        if not plt.fignum_exists(1): # Eger kullanici pencereyi kapatirsa donguden cik
            break
            
        plt.clf()
        
        # 1. SAHTE LIDAR NOKTALARI URETIMI (Point Cloud)
        points = []
        # Sol Duvar (Yolun solundaki bariyerler)
        for y in np.linspace(-5, 15, 40):
            points.append([-3.0 + np.random.normal(0, 0.05), y])
            
        # Sag Duvar (Yolun sagindaki bariyerler)
        for y in np.linspace(-5, 15, 40):
            points.append([3.0 + np.random.normal(0, 0.05), y])
            
        # Hareketli Engel (Yaya veya baska bir Arac)
        # Bizden 10 metre uzakta baslayip bize dogru yaklasiyor
        engel_y = 10.0 - (step * 0.1) 
        engel_x = 0.5 * np.sin(step * 0.1) # Yolda biraz saga sola yalpalayarak geliyor
        
        # Engele carpan Lidar lazerleri (Daginik noktalar)
        for _ in range(20):
            points.append([engel_x + np.random.normal(0, 0.2), engel_y + np.random.normal(0, 0.2)])
            
        points = np.array(points)
        
        # 2. ENGEL KUMELEME (CLUSTERING ALGORITMASI)
        # Lidar noktalarindan birbirine 0.6 metreden yakin olanlari Ayni Cisim say
        clusters = simple_clustering(points, threshold=0.6)
        
        # 3. GORSELLESTIRME VE TEHLIKE (E-STOP) ANALIZI
        ax = plt.gca()
        ax.set_xlim(-5, 5)
        ax.set_ylim(-2, 12)
        
        # Bizim Aracimiz (0,0 noktasi)
        ax.plot(0, 0, 'go', markersize=15, label="Otonom Arac (Biz)")
        
        # Kritik Guvenlik Alani (Aracin 3 metre onu, 2 metre genisligi)
        # Bu alanin icine bir obje girerse ACIL FREN calisacak.
        rect = patches.Rectangle((-1.0, 0), 2.0, 3.0, linewidth=2, edgecolor='r', facecolor='red', alpha=0.1, label="Acil Fren Alani")
        ax.add_patch(rect)
        
        danger = False
        
        # Kumeleri (Algilanan Nesneleri) Ciz
        for i, cluster in enumerate(clusters):
            cluster = np.array(cluster)
            
            # Nesnenin merkezini ve boyutlarini (Bounding Box) bul
            min_x, max_x = np.min(cluster[:, 0]), np.max(cluster[:, 0])
            min_y, max_y = np.min(cluster[:, 1]), np.max(cluster[:, 1])
            center_x = (min_x + max_x) / 2
            center_y = (min_y + max_y) / 2
            
            # Nesne, aracin onundeki "Acil Fren Alanina" girdi mi?
            if -1.0 < center_x < 1.0 and 0 < min_y < 3.0:
                danger = True
                box_color = 'red' # Tehlike: Nesneyi Kirmizi isaretle
            else:
                box_color = 'green' # Guvenli: Nesneyi Yesil isaretle
                
            # Lidar noktalarini ciz
            ax.scatter(cluster[:, 0], cluster[:, 1], s=10, color='blue')
            
            # Nesnenin etrafina kutu (Bounding Box) ciz
            width = max_x - min_x + 0.3
            height = max_y - min_y + 0.3
            rect_obs = patches.Rectangle((min_x - 0.15, min_y - 0.15), width, height, linewidth=3, edgecolor=box_color, facecolor='none')
            ax.add_patch(rect_obs)
            
            # Mesafeyi nesnenin ustune yaz
            dist = np.sqrt(center_x**2 + center_y**2)
            ax.text(min_x, max_y + 0.4, f"{dist:.1f}m", color=box_color, fontweight='bold', fontsize=10)
            
        # Tehlike durumuna gore ekran basligini guncelle
        if danger:
            title_color = 'red'
            title_text = "!!! ACIL FREN (E-STOP) AKTIF - ENGEL TESPIT EDILDI !!!"
            plt.gca().set_facecolor('#ffcccc') # Arka plani kirmizimsi yap
        else:
            title_color = 'black'
            title_text = "Lidar Ağı Temiz - Seyir Normal"
            plt.gca().set_facecolor('white')
            
        plt.title(title_text, color=title_color, fontsize=12, fontweight='bold')
        plt.xlabel("X Koordinati (m) (Sol/Sag)")
        plt.ylabel("Y Koordinati (m) (Ileri/Geri)")
        plt.grid(True, linestyle='--')
        plt.legend(loc="upper left")
        
        plt.pause(0.1) # Animasyon hizini belirler
        
    plt.ioff()
    plt.show()
    print("Test tamamlandi.")

if __name__ == "__main__":
    main()
