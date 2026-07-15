# Tek kaynak sistem durumu; sadece rt_decision yayınlar, drivetrain_node komut
# kaynağını (nav2_translation_node / keyboard_layer / doğrudan override) buna göre seçer.
uint8 EMERGENCY = 0
uint8 MANUAL = 1
uint8 START = 2
uint8 NAVIGATING = 3
uint8 SIGN_DETECT = 4
uint8 SIGN_ACTION = 5
uint8 PARKING = 6
uint8 WAIT_FOR_PASSENGER = 7
uint8 FINISH = 8

uint8 state
