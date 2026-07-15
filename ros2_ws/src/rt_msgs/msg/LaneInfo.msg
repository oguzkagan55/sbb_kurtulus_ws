std_msgs/Header header
float32 reference_distance # m, base_link +x ekseninde modelin referans noktası
float32 center_offset      # m, referansta şerit merkezi; base_link +y (sol) pozitiftir
float32 heading_error      # rad, referansta şerit teğeti; sola/CCW dönüş pozitiftir
float32 curvature          # 1/m, yalnız FIT_QUADRATIC için ölçülüdür; sola dönüş pozitiftir

uint8 FIT_CONSTANT = 0     # Tek uzamsal konum: kontrol için geçersizdir
uint8 FIT_LINEAR = 1       # Merkez + teğet güvenilir; eğrilik ölçülmemiştir
uint8 FIT_QUADRATIC = 2    # Merkez + teğet + eğrilik güvenilirdir
uint8 fit_degree           # Yukarıdaki FIT_* sabitlerinden biri
uint16 sample_count        # Sağlamlaştırma sonrasında modele giren uzamsal örnek sayısı
float32 observed_min_distance # m, modele giren en yakın base_link +x örneği
float32 observed_max_distance # m, modele giren en uzak base_link +x örneği
float32 model_confidence   # 0..1, aykırı oranı ve uyum artığına dayalı ölçüm güveni
bool valid                 # En az lineer ve asgari güven eşiğini geçen şerit modeli

float32 right_lane_offset  # m, referansta sağ komşu şerit merkezi; +sol sözleşmesi geçerlidir
bool    right_lane_valid   # sağ şerit bu karede güvenilir şekilde tespit edildi mi
float32 left_lane_offset   # m, referansta sol komşu şerit merkezi; +sol sözleşmesi geçerlidir
bool    left_lane_valid    # sol şerit bu karede güvenilir şekilde tespit edildi mi
