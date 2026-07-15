import serial
import time
import sys

def parse_gga(sentence):
    # Ornek: $GNGGA,110200.00,4101.12345,N,02859.12345,E,1,12,0.8,100.0,M,35.0,M,,*6E
    parts = sentence.split(',')
    if len(parts) < 15:
        return None
        
    try:
        time_utc = parts[1]
        lat_raw = parts[2]
        lat_dir = parts[3]
        lon_raw = parts[4]
        lon_dir = parts[5]
        fix_quality = int(parts[6])
        num_sats = int(parts[7])
        
        # Format degistirme (DDMM.MMMMM -> Decimal Degrees)
        if lat_raw and lon_raw:
            lat_deg = float(lat_raw[:2]) + float(lat_raw[2:])/60.0
            if lat_dir == 'S': lat_deg = -lat_deg
            
            lon_deg = float(lon_raw[:3]) + float(lon_raw[3:])/60.0
            if lon_dir == 'W': lon_deg = -lon_deg
            
            return {
                "lat": lat_deg,
                "lon": lon_deg,
                "fix": fix_quality,
                "sats": num_sats,
                "time": time_utc
            }
    except Exception:
        pass
    return None

def main():
    port = "/dev/ttyACM0"
    baudrates = [38400, 9600, 115200]
    
    print("="*50)
    print("ROBOTAKSI GPS (UBLOX ZED-F9P) TEST ARACI")
    print("="*50)
    
    ser = None
    for baud in baudrates:
        print(f"[*] {baud} baud hizinda baglanti deneniyor...")
        try:
            ser = serial.Serial(port, baud, timeout=2)
            
            # Flush buffer
            ser.reset_input_buffer()
            
            # Veri geliyor mu diye birkac satir oku
            valid_data_found = False
            for _ in range(20):
                line = ser.readline().decode('ascii', errors='ignore').strip()
                if line.startswith('$G'):
                    valid_data_found = True
                    print(f"[+] Baglanti basarili! ({baud} baud)")
                    break
            
            if valid_data_found:
                break
            else:
                ser.close()
                ser = None
        except Exception as e:
            pass

    if ser is None:
        print("[-] HATA: GPS modulunden veri okunamadi veya port kapali.")
        print("Lutfen kabloyu kontrol edin veya 'sudo chmod 666 /dev/ttyACM0' yazin.")
        return

    print("[*] Uydu baglantisi bekleniyor... (Cikmak icin CTRL+C)\n")
    
    try:
        while True:
            line = ser.readline().decode('ascii', errors='ignore').strip()
            if line.startswith('$GNGGA') or line.startswith('$GPGGA'):
                data = parse_gga(line)
                if data:
                    fix_status = "Yok"
                    if data['fix'] == 1: fix_status = "3D (Normal)"
                    elif data['fix'] == 2: fix_status = "DGPS"
                    elif data['fix'] == 4: fix_status = "RTK Fixed (Mukkemmel)"
                    elif data['fix'] == 5: fix_status = "RTK Float (Iyi)"
                    
                    sys.stdout.write(f"\rEnlem: {data['lat']:.6f} | Boylam: {data['lon']:.6f} | Uydu Sayisi: {data['sats']:02d} | Fix: {fix_status}      ")
                    sys.stdout.flush()
    except KeyboardInterrupt:
        print("\n\n[+] Test sonlandirildi.")
    finally:
        if ser:
            ser.close()

if __name__ == "__main__":
    main()
