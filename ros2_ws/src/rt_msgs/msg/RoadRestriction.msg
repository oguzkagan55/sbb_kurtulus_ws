# state_sign_action -> route_planner_node kenar-yasagi (ROTA_PLANLAYICI_PLANI.md M4/M6).
# /planning/road_restriction - planlayicida birikmeli kenar-ID setine donusur, yeniden cozume
# yol acar (senkron degil - SIGN_ACTION bu yayindan sonrasini beklemez, route_id degisimi
# decision_node'da iptal/yeniden-gonderimi tetikler).
std_msgs/Header header
string junction_id      # bos: rotada onumuzdeki ilk kavsak

uint8 BAN_LEFT=1
uint8 BAN_RIGHT=2
uint8 BAN_STRAIGHT=3
uint8 ONLY_LEFT=4       # mecburi yon = digerlerini yasakla (planlayici acar)
uint8 ONLY_RIGHT=5
uint8 ONLY_STRAIGHT=6
uint8 restriction
