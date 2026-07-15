std_msgs/Header header   # safety_node nihai /cmd'de now()+base_link ile yeniden damgalar

float32 steering_angle   # rad, sol +; Ackermann sanal orta açı
float32 speed            # m/s hedef hız (longitudinal)
float32 brake            # 0..1 fren oranı
bool    emergency        # true → acil durdurma
