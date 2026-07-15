import sys
import time
import math
import numpy as np
import matplotlib.pyplot as plt
import serial.tools.list_ports

try:
    from rplidar import RPLidar
except ImportError:
    print("HATA: 'rplidar' kutuphanesi eksik!")
    print("Lutfen terminalden: 'pip install rplidar-roboticia' komutunu calistirin.")
    sys.exit(1)

def find_rplidar_port():
    print("Bilgisayara bagli COM portlari otomatik taraniyor...")
    ports = serial.tools.list_ports.comports()
    for port, desc, hwid in sorted(ports):
        print(f" - Bulunan Port: {port} | Aygit: {desc}")
        
    print("\nRPLidar baglantisi test ediliyor (115200 ve 256000 baud hizlarinda), lutfen bekleyin...")
    for port, _, _ in sorted(ports):
        for baud in [115200, 256000]: # A1, A2, A3 modelleri icin tum hizlari dene
            try:
                lidar = RPLidar(port, baudrate=baud, timeout=2)
                info = lidar.get_info()
                print(f"\n[+] BASARILI! RPLidar {port} portunda ({baud} baud hizinda) bulundu!")
                print(f"[+] Cihaz Bilgisi: {info}")
                lidar.stop()
                lidar.disconnect()
                return port, baud
            except Exception:
                pass
            
    return None, None

def main():
    port, baud = find_rplidar_port()
    
    if len(sys.argv) > 1:
        port = sys.argv[1]
        baud = 115200
        # Eger baud hizi da manuel verilmek istenirse (Orn: COM5 256000)
        if len(sys.argv) > 2:
            baud = int(sys.argv[2])
        print(f"\n[!] Port manuel olarak zorlandi: {port} ({baud} baud)")

    if port is None:
        print("\n[-] HATA: RPLidar hicbir COM portunda otomatik bulunamadi!")
        print("Ekran goruntunuzde Lidar'in COM5'te oldugu goruluyor. Komutu su sekilde calistirarak baglantiyi zorlayabilirsiniz:")
        print("python standalone_tests/test_real_rplidar.py COM5")
        print("\nCozum Adimlari:")
        print("1. KABLO: USB kablosunun tam oturdugundan ve guc verdiginden emin olun (Lidar donmeli).")
        print("2. SURUCU (DRIVER) EKSIK OLABILIR:")
        print("   - Windows 'Aygit Yoneticisi'ni acin.")
        print("   - 'Diger Aygitlar' veya 'Baglanti Noktalari (COM)' kisminda sari unlemli bir cihaz (Orn: CP2102) var mi kontrol edin.")
        print("   - Varsa Google'a 'CP210x VCP Windows Driver' yazip indirip kurmaniz gerekir.")
        return
        
    print(f"\n{port} ({baud} baud) uzerinden Canli Lidar (Lazer) Yayini Baslatiliyor...")
    
    lidar = RPLidar(port, baudrate=baud)
    
    # Canli radar grafigi olustur (Kutupsal - Polar)
    plt.ion()
    fig, ax = plt.subplots(subplot_kw={'projection': 'polar'})
    ax.set_rmax(6000) # 6000 mm (6 metre) menzil gosterimi
    ax.set_rticks([1000, 2000, 3000, 4000, 5000, 6000])  # Metre cizgileri
    ax.grid(True)
    ax.set_title("RPLidar Canli Veri Yayini (Gercek Zamanli)", va='bottom')
    
    points_plot, = ax.plot([], [], 'r.', markersize=3)
    
    try:
        print("\nLidar motoru donduruluyor... Cikmak icin grafigi kapatin.")
        for scan in lidar.iter_scans(max_buf_meas=500):
            angles = []
            distances = []
            # scan elemanlari: (kalite, aci_derece, mesafe_mm)
            for _, angle, distance in scan:
                if distance > 0: # Sifir olan hatali okumalari filtrele
                    angles.append(math.radians(angle))
                    distances.append(distance)
                    
            points_plot.set_data(angles, distances)
            plt.pause(0.001)
            
            if not plt.fignum_exists(fig.number):
                break
                
    except KeyboardInterrupt:
        print("\nTest kullanici tarafindan durduruldu.")
    except Exception as e:
        print(f"\nOkuma sirasinda hata olustu: {e}")
    finally:
        print("\nLidar durduruluyor ve baglanti kapatiliyor...")
        try:
            lidar.stop()
            lidar.stop_motor()
            lidar.disconnect()
        except:
            pass
        plt.ioff()
        plt.close()

if __name__ == '__main__':
    main()
