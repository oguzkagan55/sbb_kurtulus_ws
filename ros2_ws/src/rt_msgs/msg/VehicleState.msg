std_msgs/Header header   # aktif backend feedback alınma zamanını damgalar; frame_id "base_link"

float32 speed             # m/s ölçülen
float32 steering_angle    # rad ölçülen (enkoder/joint feedback)
float32 brake             # 0..1 ölçülen fren oranı

uint8 MODE_MANUAL=0
uint8 MODE_AUTONOMOUS=1
uint8 MODE_EMERGENCY=2
uint8 mode                # MODE_* enum

bool   estop_pressed      # fiziksel/yazılım E-stop aktif
bool   actuation_ready    # link/config/feedback sağlıklı, kontrolcü komut kabul edebilir (DISARMED'da da true olabilir)
bool   armed               # fiziksel çıkışların hareket hedefi uygulamasına ayrıca izin verildi
uint32 fault_code         # bit anlamları mimari dokümanda/firmware header'ında tanımlı
