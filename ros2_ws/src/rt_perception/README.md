# rt_perception

Algılama düğümleri: şerit tespiti, lidar engel tespiti ve tabela testi için bir mock yayıncı.

## Düğümler (`scripts/`)

| Düğüm | Görev | Abone | Yayın |
|---|---|---|---|
| `lane_detector_node.py` | Kuş bakışı + histogram tabanlı şerit tespiti. İnce boyuna dilimlerin merkezlerine sağlam polinom uydurup yerel modeli sabit bir `base_link +x` referansında verir. | `/camera/image_raw` | `/perception/lane`, `/perception/lane_debug` (yalnızca abone varsa render edilir) |
| `lidar_obstacle_node.py` | Ön koni (varsayılan ±90°) içindeki en yakın engelin mesafe/açısını bulur. | `/scan` | `/sensor/ums1`, `/perception/obstacle_angle` |
| `mock_sign_publisher.py` | **Test aracı**, varsayılan launch setinde değil. Gerçek tabela/yaya/ışık görü düğümleri yazılana kadar `rt_decision`'ın SIGN_DETECT/SIGN_ACTION mantığını sentetik veriyle tetikler. | — | `/perception/sign_candidate`, `/perception/sign_classified` |

`/camera/image_raw` hem gerçek araçta (`usb_cam`, launch dosyalarında remap edilir) hem sim'de
(`bridge.yaml`) aynı isim — `lane_detector_node.py` değişmeden ikisinde de çalışır.

Şerit maskesi gri görüntüde sabit eşik kullanmaz. HLS-L kanalı kare başına Otsu ile (veya
`lightness_threshold_mode: adaptive` seçilirse uzamsal adaptive threshold ile), sarı çizgiler
HLS hue+saturation ile çıkarılır. L ve S kanallarındaki Sobel-X gradyanı renk maskesini doğrular;
böylece BEV'de boyuna uzanan çizgiler korunurken yaya geçidi, parlama ve geniş parlak yüzeylerin
etkisi azaltılır. Bütün eşikler ve çekirdek boyutları `rt_bringup/config/lane_detector.yaml`'dadır.

Bu düğüm görünen şeridin merkezini ve yönünü ölçer; hedef şerit seçmez. Hangi yönlü şeridin
kullanılacağı `route_graph.yaml` ve rota planlayıcı tarafından belirlenir, MPPI içindeki
`LaneKeepingCritic` ise bu ölçümü seçilmiş rota çevresinde şeritte kalma maliyeti olarak kullanır.
`LaneInfo.header.frame_id=base_link` sözleşmesinde `reference_distance` ileri (+x),
`center_offset` sol (+y), `heading_error` ve `curvature` sola dönüş için pozitiftir. Sabit referans
`lane_reference_distance_m`, kamera-merkezinden araç-merkezine dönüşüm ise
`cam_forward_offset_m` ile `rt_bringup/config/lane_detector.yaml` içinde ayarlanır.

Kontrol uyumu, BEV'i varsayılan 12 yakın→uzak dilimde örnekler ve komşu çizgiye sıçrayan
örnekleri artık eşiğiyle ayıklar. Tek uzamsal konum `FIT_CONSTANT/valid=false` olur; yeterli
boyuna açıklığı olan iki veya daha fazla konum `FIT_LINEAR`, en az beş örnek ve 2 m açıklık ise
`FIT_QUADRATIC` üretir. Mesaj ayrıca sağlam örnek sayısını, gerçekten gözlenen boyuna aralığı ve
uyum güvenini taşır. Ana `center_offset`/`heading_error`/`curvature` üçlüsüne zamansal EMA
uygulanmaz; böylece aynı kontrol çevriminde geometrinin farklı zamanlara ait bileşenleri
birleştirilmez. `ema_alpha` yalnız debug işareti ve komşu-şerit ofseti içindir.

## Bilinen boşluk

`obstacle_detector.py` dosyası vardır ama `CMakeLists.txt`'de kurulu DEĞİL (ölü kod) ve kendi
mantığı da taslak (`obstacle_detected` hep `False`) — çalışan engel tespiti `lidar_obstacle_node.py`
üzerinden yapılır. Tabela/yaya/trafik ışığı gerçek görü düğümleri (sign_detector_node,
pedestrian_detector_node, traffic_light_node) henüz yazılmadı; `mock_sign_publisher.py` bunların
yerini test amaçlı tutar.
