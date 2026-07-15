import serial
import time
import sys
import threading

def read_from_port(ser):
    while True:
        try:
            if ser.in_waiting > 0:
                line = ser.readline().decode('utf-8').strip()
                print(f"[ARDUINO'DAN GELEN] -> {line}")
        except:
            break

def main():
    port = "COM3"
    if len(sys.argv) > 1:
        port = sys.argv[1]
        
    baudrate = 115200
    
    print(f"[{port}] portuna {baudrate} baud ile baglanilmaya calisiliyor...")
    print("NOT: Arduino baska bir porta (Orn: COM5) bagliysa komutu soyle calistirin: python test_mcu_protocol.py COM5")
    
    try:
        ser = serial.Serial(port, baudrate, timeout=1)
        time.sleep(2) # Arduino'nun resetlenmesi icin bekleme suresi
        print("\nBaglanti basarili! Test basliyor...\n")
    except serial.SerialException as e:
        print(f"\nHATA: {port} portu acilamadi!")
        print("Lutfen Arduino'nun takili oldugundan, Arduino IDE Seri Port Ekrani'nin KALI oldugundan ve dogru portu yazdiginizdan emin olun.")
        return

    # Arduino'dan gelenleri dinlemek icin arka planda bir thread calistir
    thread = threading.Thread(target=read_from_port, args=(ser,))
    thread.daemon = True
    thread.start()
    
    try:
        # Sahte hiz ve direksiyon komutlari silsilesi
        commands = [
            (1.0, 0.0),    # Duz git
            (1.5, 20.0),   # Saga hafif kir
            (1.5, 45.0),   # Saga sert kir
            (2.0, 0.0),    # Hizlan ve duz git
            (0.5, -30.0),  # Yavasla ve sola kir
            (0.0, 0.0)     # Dur
        ]
        
        for speed, steer in commands:
            cmd_str = f"$CMD,{speed},{steer}\n"
            print(f"\n[BILGISAYARDAN GIDEN] <- {cmd_str.strip()}")
            ser.write(cmd_str.encode('utf-8'))
            
            # Watchdog'u test etmek icin surekli degil, 1 saniye aralikli gonderiyoruz
            time.sleep(1.0)
            
        print("\nSon komut gonderildi. GUVENLIK (WATCHDOG) test ediliyor...")
        print("Bilgisayardan komut kesildi, Arduino'nun motor hizini '0.00' yapmasini (otomatik durmasini) izleyin:")
        time.sleep(3.0) # 3 saniye komut gitmeyecek, Arduino'nun motorlari sifirladigi gorulmeli
        
    except KeyboardInterrupt:
        print("\nTest kullanici tarafindan durduruldu.")
    finally:
        ser.close()
        print("Baglanti kapatildi.")

if __name__ == "__main__":
    main()
