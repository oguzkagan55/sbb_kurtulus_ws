# Iki asamali tabela algilayicinin 2. asamasi: ORB sablon eslesmesiyle siniflandirma.
# Yuksek debounce bariyeri. Yaya/isik tetikleyicileri de (23-sinif tabela siniflandiricisinin
# disinda, kendi algilama kaynaklarindan) SIGN_DETECT->SIGN_ACTION protokolunu paylasmak icin
# ayni mesaji kullanir; PEDESTRIAN/RED_LIGHT/GREEN_LIGHT bu yuzden 23 tabela sinifina eklenmistir.

# --- Yon/kavsak tabelalari (11) - rt_decision senkron NavigateToPose ile yeniden rota cizer ---
uint8 ADA_ETRAFINDA_DONUNUZ = 0
uint8 GIRISI_OLMAYAN_YOL = 1
uint8 ILERDEN_SAGA_MECBURI_YON = 2
uint8 ILERDEN_SOLA_MECBURI_YON = 3
uint8 ILERI_MECBURI_YON = 4
uint8 ILERI_VE_SAG_MECBURI_YON = 5
uint8 ILERI_VE_SOLA_MECBURI_YON = 6
uint8 SAGA_DONULMEZ = 7
uint8 SAGA_MECBURI_YON = 8
uint8 SOLA_DONULMEZ = 9
uint8 SOLA_MECBURI_YON = 10

# --- Serit pozisyonu tavsiyeleri (5) - Nav2 hedefine dokunmaz, serit takip onyargisina beslenir ---
uint8 IKI_YON_YOL = 11
uint8 SAGDAN_GIDINIZ = 12
uint8 SERIT_DUZENLEME_SAGA = 13
uint8 SERIT_DUZENLEME_SOLA = 14
uint8 SOLDAN_GIDINIZ = 15

# --- Diger davranis kategorileri (7) ---
uint8 DUR = 16                  # SIGN_ACTION: dur-ve-devam-et
uint8 DURAK = 17                # WAIT_FOR_PASSENGER fazina gecis
uint8 ISIKLI_ISARET = 18        # onde trafik isigi var uyarisi (SIGN_DETECT capping)
uint8 PARK_ETMEK_YASAKTIR = 19
uint8 PARK_YERI = 20            # PARKING fazina gecis
uint8 TUNEL = 21
uint8 YAYA_GECIDI = 22

# --- Yaya/trafik isigi guvenlik tetikleyicileri (23-sinif siniflandiricinin disinda,
#     kendi algilama kaynaklarindan besleniyor - bkz. dosya basi not) ---
uint8 PEDESTRIAN = 23
uint8 RED_LIGHT = 24
uint8 GREEN_LIGHT = 25

uint8 sign_type
float32 confidence
float32 distance
bool valid
