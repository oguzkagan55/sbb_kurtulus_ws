#!/usr/bin/env python3
"""lane_detector_node: kus-bakisi + histogram tabanli serit tespiti, /perception/lane
(rt_msgs/LaneInfo) yayinlar. /camera/image_raw'a abone olur (SISTEM_MIMARISI SS4 sozlesmesi) -
hem gercek arac (usb_cam, sensors.launch.py/test_video.launch.py'de remap edilir) hem sim
(bridge.yaml) bu adi kullanir, boylece ayni dugum degismeden ikisinde de calisir.

BEV donusumu elle secilmis noktalarla degil, kamera montaj geometrisinden (yukseklik, asagi
bakis acisi, HFOV - hepsi parametre, bkz. rt_bringup/config/lane_detector.yaml) turetilen
homografiyle yapilir. Boylece BEV pikselleri metrik olarak anlamlidir (m_per_px kesin) ve
kaynak goruntu cozunurlugu ne olursa olsun (sim 1280x720, gercek kamera farkli olabilir)
en-boy orani bozan bir on-resize gerekmez. BEV yalnizca +-bev_lateral_halfwidth_m'lik bir
seridi kapsar - kaldirim adalari, bariyerler ve binalar cogunlukla goruntuye hic girmez
(eski tam-kare warp'in "duvar cizgisini serit sanma" hatasinin ana kaynagi buydu).

Üç kaba yatay bant (near/mid/far) komşu-şerit ve debug tespitini besler. Kontrol modeli aynı
kareyi yakın→uzak ince dilimlerle tarar; aykırı merkezleri bastırıp gözlenen boyuna açıklığa
göre sabit, doğrusal veya ikinci derece polinom uydurur. center_offset, heading_error ve
curvature aynı güncel-kare modelinden üretilir; ana modele zamansal EMA uygulanmaz.
"""

from dataclasses import dataclass
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rt_msgs.msg import LaneInfo
from cv_bridge import CvBridge
import cv2
import numpy as np

from lane_mask import LaneMaskConfig, build_lane_mask

# BEV cikti boyutu sabit: metrik kapsama alani parametrelerle belirlenir, cozunurluk degil.
BEV_W, BEV_H = 640, 480


@dataclass(frozen=True)
class LaneModelFit:
    """Tek karedeki sağlam uzamsal uyumun kontrol sözleşmesi."""

    center_offset: float
    heading_error: float
    curvature: float
    degree: int
    sample_count: int
    input_sample_count: int
    observed_min_distance: float
    observed_max_distance: float
    rms_error: float
    confidence: float


def _fit_degree(forward_points_m, min_linear_span_m, min_quadratic_points,
                min_quadratic_span_m):
    if len(forward_points_m) < 2:
        return 0
    span = float(np.ptp(forward_points_m))
    if len(forward_points_m) >= min_quadratic_points and span >= min_quadratic_span_m:
        return 2
    if span >= min_linear_span_m:
        return 1
    return 0


def fit_lane_model(forward_points_m, offset_points_m, reference_distance_m,
                   min_linear_span_m=0.75, min_quadratic_points=5,
                   min_quadratic_span_m=2.0, outlier_threshold_m=0.35):
    """Uzamsal örneklerden aykırı değerlere dayanıklı yerel şerit modeli çıkarır."""
    if len(forward_points_m) != len(offset_points_m) or len(forward_points_m) == 0:
        raise ValueError('Şerit modeli için eşit sayıda ve en az bir nokta gerekir.')
    if min_linear_span_m <= 0.0 or min_quadratic_points < 3:
        raise ValueError('Şerit uyum derecesi eşikleri pozitif ve tutarlı olmalıdır.')
    if min_quadratic_span_m < min_linear_span_m or outlier_threshold_m <= 0.0:
        raise ValueError('Şerit uyum açıklığı/artık eşikleri geçersizdir.')

    forward = np.asarray(forward_points_m, dtype=np.float64)
    offsets = np.asarray(offset_points_m, dtype=np.float64)
    finite = np.isfinite(forward) & np.isfinite(offsets)
    forward = forward[finite]
    offsets = offsets[finite]
    if forward.size == 0:
        raise ValueError('Şerit modeli için sonlu en az bir nokta gerekir.')

    order = np.argsort(forward)
    forward = forward[order]
    offsets = offsets[order]
    input_sample_count = int(forward.size)
    degree = _fit_degree(
        forward, min_linear_span_m, min_quadratic_points, min_quadratic_span_m)

    inliers = np.ones(forward.shape, dtype=bool)
    coefficients = np.polyfit(forward, offsets, degree)
    # Sabit eşikle üç Huber yeniden-ağırlıklandırması, komşu şeride sıçrayan dilimleri
    # bastırır. Rastgele örnekleme kullanılmadığı için aynı kare aynı modeli üretir.
    for _ in range(3):
        residuals = np.abs(offsets - np.polyval(coefficients, forward))
        weights = np.minimum(
            1.0, outlier_threshold_m / np.maximum(residuals, 1e-9))
        coefficients = np.polyfit(forward, offsets, degree, w=weights)

    residuals = np.abs(offsets - np.polyval(coefficients, forward))
    inliers = residuals <= outlier_threshold_m
    if not np.any(inliers):
        # En küçük artık, tüm örnekleri reddetmekten daha açıklanabilir bir geçersiz modeldir.
        inliers[int(np.argmin(residuals))] = True

    inlier_forward = forward[inliers]
    inlier_offsets = offsets[inliers]
    degree = _fit_degree(
        inlier_forward, min_linear_span_m, min_quadratic_points,
        min_quadratic_span_m)
    coefficients = np.polyfit(inlier_forward, inlier_offsets, degree)
    fitted_offsets = np.polyval(coefficients, inlier_forward)
    rms_error = float(np.sqrt(np.mean(np.square(inlier_offsets - fitted_offsets))))

    if degree == 2:
        a, b, c = (float(value) for value in coefficients)
    elif degree == 1:
        a = 0.0
        b, c = (float(value) for value in coefficients)
    else:
        a = 0.0
        b = 0.0
        c = float(coefficients[0])

    slope = 2.0 * a * reference_distance_m + b
    center_offset = (
        a * reference_distance_m ** 2 + b * reference_distance_m + c)
    heading_error = math.atan2(slope, 1.0)
    curvature = 2.0 * a / (1.0 + slope ** 2) ** 1.5
    inlier_ratio = float(inlier_forward.size) / float(input_sample_count)
    residual_quality = 1.0 / (1.0 + (rms_error / outlier_threshold_m) ** 2)
    confidence = float(np.clip(inlier_ratio * residual_quality, 0.0, 1.0))
    return LaneModelFit(
        center_offset=center_offset,
        heading_error=heading_error,
        curvature=curvature,
        degree=degree,
        sample_count=int(inlier_forward.size),
        input_sample_count=input_sample_count,
        observed_min_distance=float(np.min(inlier_forward)),
        observed_max_distance=float(np.max(inlier_forward)),
        rms_error=rms_error,
        confidence=confidence,
    )


class LaneDetectorNode(Node):
    def __init__(self):
        super().__init__('lane_detector_node')

        # Tunable'lar rt_bringup/config/lane_detector.yaml'dan gelir (AGENTS.md kurali);
        # buradaki varsayilanlar sim kamerasiyla (URDF robotaksi.urdf.xacro) eslesir.
        self.declare_parameter('cam_hfov_rad', 1.396)       # URDF usb_cam_sensor horizontal_fov
        self.declare_parameter('cam_height_m', 0.4)         # base 0.3 + camera_joint z 0.1
        self.declare_parameter('cam_pitch_rad', 0.26)       # camera_joint rpy pitch ile AYNI olmali
        self.declare_parameter('cam_forward_offset_m', 1.5)
        self.declare_parameter('bev_forward_min_m', 3.0)    # BEV alt kenari (kameradan ileri, m)
        self.declare_parameter('bev_lateral_halfwidth_m', 4.0)
        self.declare_parameter('lane_reference_distance_m', 6.0)
        self.declare_parameter('lightness_threshold_mode', 'otsu')
        self.declare_parameter('blur_kernel_px', 5)
        self.declare_parameter('adaptive_block_size_px', 51)
        self.declare_parameter('adaptive_c', -5.0)
        self.declare_parameter('yellow_hue_min', 15)
        self.declare_parameter('yellow_hue_max', 40)
        self.declare_parameter('yellow_saturation_min', 80)
        self.declare_parameter('yellow_lightness_min', 40)
        self.declare_parameter('sobel_kernel_px', 3)
        self.declare_parameter('sobel_dilate_kernel_px', 7)
        self.declare_parameter('morphology_open_kernel_px', 3)
        self.declare_parameter('morphology_close_kernel_px', 5)
        self.declare_parameter('half_lane_width_m', 1.75)   # 7 m yol / 2 serit -> 3.5 m serit
        self.declare_parameter('ema_alpha', 0.2)
        self.declare_parameter('min_column_fill', 0.15)     # histogram tepe esigi (bant doluluk orani)
        self.declare_parameter('max_line_width_m', 0.6)     # bundan genis parlak blob = cizgi degil
        self.declare_parameter('search_radius_m', 0.9)      # pencereli aramada yarim-seride eklenen pay
        self.declare_parameter('fit_slice_count', 12)
        self.declare_parameter('fit_min_linear_span_m', 0.75)
        self.declare_parameter('fit_min_quadratic_points', 5)
        self.declare_parameter('fit_min_quadratic_span_m', 2.0)
        self.declare_parameter('fit_outlier_threshold_m', 0.35)
        self.declare_parameter('fit_min_confidence', 0.25)

        self.hfov = float(self.get_parameter('cam_hfov_rad').value)
        self.cam_h = float(self.get_parameter('cam_height_m').value)
        self.cam_pitch = float(self.get_parameter('cam_pitch_rad').value)
        self.cam_forward_offset = float(
            self.get_parameter('cam_forward_offset_m').value)
        self.x_min = float(self.get_parameter('bev_forward_min_m').value)
        self.y_half = float(self.get_parameter('bev_lateral_halfwidth_m').value)
        self.lane_reference_distance = float(
            self.get_parameter('lane_reference_distance_m').value)
        self.ema_alpha = float(self.get_parameter('ema_alpha').value)
        self.min_column_fill = float(self.get_parameter('min_column_fill').value)
        self.fit_slice_count = int(self.get_parameter('fit_slice_count').value)
        self.fit_min_linear_span = float(
            self.get_parameter('fit_min_linear_span_m').value)
        self.fit_min_quadratic_points = int(
            self.get_parameter('fit_min_quadratic_points').value)
        self.fit_min_quadratic_span = float(
            self.get_parameter('fit_min_quadratic_span_m').value)
        self.fit_outlier_threshold = float(
            self.get_parameter('fit_outlier_threshold_m').value)
        self.fit_min_confidence = float(
            self.get_parameter('fit_min_confidence').value)
        if not 3 <= self.fit_slice_count <= BEV_H:
            raise ValueError('fit_slice_count 3 ile BEV yüksekliği arasında olmalıdır.')
        if self.fit_min_linear_span <= 0.0:
            raise ValueError('fit_min_linear_span_m pozitif olmalıdır.')
        if not 3 <= self.fit_min_quadratic_points <= self.fit_slice_count:
            raise ValueError(
                'fit_min_quadratic_points 3 ile fit_slice_count arasında olmalıdır.')
        if self.fit_min_quadratic_span < self.fit_min_linear_span:
            raise ValueError(
                'fit_min_quadratic_span_m lineer açıklıktan küçük olamaz.')
        if self.fit_outlier_threshold <= 0.0:
            raise ValueError('fit_outlier_threshold_m pozitif olmalıdır.')
        if not 0.0 <= self.fit_min_confidence <= 1.0:
            raise ValueError('fit_min_confidence 0..1 aralığında olmalıdır.')

        # BEV izotropik: yanal kapsama genisligi cozunurluge bolununce m/px cikar, ileri
        # kapsama da ayni olcekle BEV_H uzerinden turetilir (ayri bir parametre DEGIL).
        self.m_per_px = 2.0 * self.y_half / BEV_W
        self.x_max = self.x_min + BEV_H * self.m_per_px
        observed_x_min = self.cam_forward_offset + self.x_min
        observed_x_max = self.cam_forward_offset + self.x_max
        if not observed_x_min <= self.lane_reference_distance <= observed_x_max:
            raise ValueError(
                'lane_reference_distance_m kamera BEV gözlem aralığında olmalıdır: '
                f'{observed_x_min:.2f}–{observed_x_max:.2f} m')
        self.half_lane_px = float(self.get_parameter('half_lane_width_m').value) / self.m_per_px
        self.max_peak_width_px = int(
            float(self.get_parameter('max_line_width_m').value) / self.m_per_px)
        self.search_radius_px = (
            float(self.get_parameter('search_radius_m').value) / self.m_per_px)

        self.mask_config = LaneMaskConfig(
            lightness_threshold_mode=str(
                self.get_parameter('lightness_threshold_mode').value),
            blur_kernel_px=int(self.get_parameter('blur_kernel_px').value),
            adaptive_block_size_px=int(
                self.get_parameter('adaptive_block_size_px').value),
            adaptive_c=float(self.get_parameter('adaptive_c').value),
            yellow_hue_min=int(self.get_parameter('yellow_hue_min').value),
            yellow_hue_max=int(self.get_parameter('yellow_hue_max').value),
            yellow_saturation_min=int(
                self.get_parameter('yellow_saturation_min').value),
            yellow_lightness_min=int(
                self.get_parameter('yellow_lightness_min').value),
            max_line_width_px=self.max_peak_width_px,
            sobel_kernel_px=int(self.get_parameter('sobel_kernel_px').value),
            sobel_dilate_kernel_px=int(
                self.get_parameter('sobel_dilate_kernel_px').value),
            morphology_open_kernel_px=int(
                self.get_parameter('morphology_open_kernel_px').value),
            morphology_close_kernel_px=int(
                self.get_parameter('morphology_close_kernel_px').value),
        )

        from rclpy.qos import qos_profile_sensor_data
        self.subscription = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, qos_profile_sensor_data)
        self.lane_pub = self.create_publisher(LaneInfo, '/perception/lane', 10)
        self.debug_pub = self.create_publisher(Image, '/perception/lane_debug', 10)

        self.bridge = CvBridge()
        self.matrix = None
        self.matrix_src_size = None   # homografi kaynak goruntu boyutuna baglidir, lazy kurulur
        self.bev_valid_mask = None
        self.smoothed_lane_center = BEV_W / 2.0
        self.debug_lane_was_valid = False
        # Komsu serit merkezleri ilk tespite kadar tanimsiz (varsayilan konum yok - "sagda/
        # solda bir serit var" iddiasi ancak gorulunce anlamli), ilk gecerli okumada baslatilir.
        self.smoothed_right_lane_offset_m = None
        self.smoothed_left_lane_offset_m = None
        self.right_lane_was_valid = False
        self.left_lane_was_valid = False

        self.get_logger().info(
            f'Lane Detector Node baslatildi. BEV: {2 * self.y_half:.1f} m x '
            f'{self.x_max - self.x_min:.1f} m ({self.x_min:.1f}-{self.x_max:.1f} m ileri), '
            f'{self.m_per_px * 1000:.1f} mm/px, base_link referansi: '
            f'{self.lane_reference_distance:.1f} m')

    def _compute_bev_matrix(self, img_w, img_h):
        """Yer duzlemi (X ileri, Y sol; kamera yuksekligi/egimine gore) -> goruntu pikseli
        pinhole izdusumu ile 4 referans nokta kurulur, homografi cv2'den alinir. Kare piksel
        varsayimi: fy = fx (sim kamerasi ve tipik USB kameralar icin gecerli)."""
        fx = (img_w / 2.0) / math.tan(self.hfov / 2.0)
        cx, cy = img_w / 2.0, img_h / 2.0
        sp, cp = math.sin(self.cam_pitch), math.cos(self.cam_pitch)

        def project(x_fwd, y_left):
            # Optik cerceve: z ileri (egik), x sag, y asagi. Yer noktasi (X, Y, -h).
            x_opt = -y_left
            y_opt = -x_fwd * sp + self.cam_h * cp
            z_opt = x_fwd * cp + self.cam_h * sp
            return [cx + fx * x_opt / z_opt, cy + fx * y_opt / z_opt]

        src = np.float32([project(self.x_max, self.y_half),
                          project(self.x_max, -self.y_half),
                          project(self.x_min, self.y_half),
                          project(self.x_min, -self.y_half)])
        dst = np.float32([[0, 0], [BEV_W, 0], [0, BEV_H], [BEV_W, BEV_H]])
        self.matrix = cv2.getPerspectiveTransform(src, dst)
        self.matrix_src_size = (img_w, img_h)
        source_valid = np.full((img_h, img_w), 255, dtype=np.uint8)
        self.bev_valid_mask = cv2.warpPerspective(
            source_valid,
            self.matrix,
            (BEV_W, BEV_H),
            flags=cv2.INTER_NEAREST,
        )

    @staticmethod
    def _peak_width(histogram, peak_idx, band_height):
        """peak_idx etrafinda band_height*255*0.5 uzerinde kalan bitisik kolon sayisi - serit
        cizgisi ince (~0.15 m), kaldirim adasi/donel kavsak adasi genis beyaz blob; genis
        olani reddetmek icin kullanilir."""
        threshold = band_height * 255 * 0.5
        left = peak_idx
        while left > 0 and histogram[left - 1] > threshold:
            left -= 1
        right = peak_idx
        while right < len(histogram) - 1 and histogram[right + 1] > threshold:
            right += 1
        return right - left + 1

    def _window_peak_px(self, histogram, x_lo, x_hi, band_height):
        """[x_lo, x_hi) piksel araligindaki en guclu tek tepeyi arar; min_column_fill esigini
        gecmiyorsa veya _peak_width max_peak_width_px'i asiyorsa (genis blob, cizgi degil)
        None doner. histogram TAM bant histogrami olmali (peak_width'in komsuluk taramasi
        icin) - x_lo/x_hi yalnizca arama penceresini sinirlar."""
        x_lo = max(0, int(x_lo))
        x_hi = min(len(histogram), int(x_hi))
        if x_hi <= x_lo:
            return None
        min_peak = self.min_column_fill * band_height * 255
        window = histogram[x_lo:x_hi]
        if np.max(window) <= min_peak:
            return None
        candidate = int(np.argmax(window)) + x_lo
        if self._peak_width(histogram, candidate, band_height) <= self.max_peak_width_px:
            return candidate
        return None

    def _outer_lane_center_px(self, histogram, boundary_x, sign, band_height):
        """boundary_x (mevcut seridin near banttaki sinirlarindan biri), sign yonunde
        (sag icin +1.0, sol icin -1.0) bir serit-genisligi otede ikinci bir sinir cizgisi
        arar; bulunursa iki cizginin ortasi (komsu seridin merkezi, px) dondurulur - yol
        burada biterse (komsu serit yok, boundary_x zaten yol kenari) None doner."""
        lane_width_px = 2.0 * self.half_lane_px
        probe_center = boundary_x + sign * lane_width_px
        outer_x = self._window_peak_px(
            histogram, probe_center - self.search_radius_px,
            probe_center + self.search_radius_px, band_height)
        if outer_x is None:
            return None
        return (boundary_x + outer_x) / 2.0

    def _band_lane_center_px(self, mask, y0, y1, center_hint=None):
        """Tek yatay bantta ([y0:y1) satirlari) serit MERKEZINI piksel cinsinden kestirir.
        center_hint verilirse arama hint +- (yarim_serit + arama_yaricapi) penceresine
        sinirlanir ve sol/sag ayrimi hint'te yapilir - boylece pencereli modda da bulunan
        tepeler SINIR cizgileridir ve tek-cizgi durumunda +-yarim_serit kaydirmasi her iki
        modda ayni anlama gelir. (None, False) = bu bantta gecerli tespit yok."""
        band = mask[y0:y1, :]
        histogram = np.sum(band, axis=0).astype(np.int64)
        band_height = y1 - y0

        if center_hint is not None:
            radius = self.half_lane_px + self.search_radius_px
            lo = max(0, int(center_hint - radius))
            hi = min(BEV_W, int(center_hint + radius))
            windowed = np.zeros_like(histogram)
            windowed[lo:hi] = histogram[lo:hi]
            histogram = windowed
            midpoint = int(np.clip(center_hint, 1, BEV_W - 1))
        else:
            midpoint = BEV_W // 2

        left_x = self._window_peak_px(histogram, 0, midpoint, band_height)
        right_x = self._window_peak_px(histogram, midpoint, BEV_W, band_height)

        if left_x is not None and right_x is not None:
            return (left_x + right_x) / 2.0, True
        single = left_x if left_x is not None else right_x
        if single is not None:
            # Tek tepe: hint'e yakinsa (yarim seridin yarisindan az) bu, izlenen merkez
            # hattinin kendisidir (or. arac kesikli orta cizginin USTUNDE giderken - Nav2
            # global plani 7 m koridorun ortasindan gecirir, bu nominal bir durumdur) ve
            # oldugu gibi dondurulur; uzaksa serit SINIRIdir, merkez yarim-serit oteye kayar.
            if center_hint is not None and abs(single - center_hint) < self.half_lane_px / 2:
                return float(single), True
            if left_x is not None:
                return left_x + self.half_lane_px, True
            return right_x - self.half_lane_px, True
        return None, False

    def _lane_center_samples(self, mask, initial_hint=None):
        """BEV'i yakın->uzak ince dilimlerle tarayıp metrik merkez örnekleri üretir."""
        edges = np.linspace(0, BEV_H, self.fit_slice_count + 1, dtype=np.int32)
        forward_points_m = []
        offset_points_m = []
        debug_points = []
        center_hint = initial_hint
        for index in range(self.fit_slice_count - 1, -1, -1):
            y0 = int(edges[index])
            y1 = int(edges[index + 1])
            center_x, valid = self._band_lane_center_px(
                mask, y0, y1, center_hint=center_hint)
            if not valid:
                continue
            center_hint = center_x
            center_row = (y0 + y1) / 2.0
            camera_forward_m = self.x_min + (BEV_H - center_row) * self.m_per_px
            forward_points_m.append(self.cam_forward_offset + camera_forward_m)
            offset_points_m.append(-(center_x - BEV_W / 2.0) * self.m_per_px)
            debug_points.append((int(center_x), int(center_row)))
        return forward_points_m, offset_points_m, debug_points

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"CvBridge Error: {e}")
            return

        img_h, img_w = frame.shape[:2]
        if self.matrix_src_size != (img_w, img_h):
            self._compute_bev_matrix(img_w, img_h)

        # Kaynak kare dogrudan metrik BEV'e warp edilir - ara resize yok.
        birds_eye = cv2.warpPerspective(frame, self.matrix, (BEV_W, BEV_H))

        mask_result = build_lane_mask(birds_eye, self.mask_config, self.bev_valid_mask)
        lane_mask = mask_result.mask

        # Debug goruntusu SADECE bir abone varsa olusturulur (RViz/rqt acikken) - headless
        # kosularda cizim maliyeti odenmesin.
        output = birds_eye.copy() if self.debug_pub.get_subscription_count() > 0 else None

        # Uc bant: near tam-genislik arar, mid/far bir onceki gecerli merkez etrafinda
        # pencerelenir (kayan-pencere yaklasimi). raw merkez = en yakin gecerli bant.
        near_x, near_valid = self._band_lane_center_px(lane_mask, 240, 480, center_hint=None)
        mid_hint = near_x if near_valid else None
        mid_x, mid_valid = self._band_lane_center_px(
            lane_mask, 120, 240, center_hint=mid_hint)
        far_hint = mid_x if mid_valid else mid_hint
        far_x, far_valid = self._band_lane_center_px(lane_mask, 0, 120, center_hint=far_hint)

        car_center = BEV_W / 2.0
        coarse_lane_valid = near_valid or mid_valid or far_valid
        if near_valid:
            raw_lane_center = near_x
        elif mid_valid:
            # Kesikli cizgi boslugu: near bosluga denk geldiyse ileri bantlar devralir.
            raw_lane_center = mid_x
        elif far_valid:
            raw_lane_center = far_x
        else:
            raw_lane_center = self.smoothed_lane_center

        if coarse_lane_valid:
            if self.debug_lane_was_valid:
                self.smoothed_lane_center = (
                    self.ema_alpha * raw_lane_center
                    + (1 - self.ema_alpha) * self.smoothed_lane_center)
            else:
                # Bu EMA yalnızca debug işaretini yumuşatır; kontrol modeli güncel karede kalır.
                self.smoothed_lane_center = raw_lane_center
        self.debug_lane_was_valid = coarse_lane_valid

        # Üç kaba bant komşu-şerit/debug sözleşmesini korur; kontrol modeli ise aynı maskeyi
        # ince dilimlerle örnekler. Böylece far dilimi kaybolduğunda near bölgesinin kendi
        # uzamsal eğimi tek bir noktaya çökmez.
        forward_pts_m, offset_pts_m, fit_debug_points = self._lane_center_samples(
            lane_mask, initial_hint=near_x if near_valid else None)
        fit = None
        if forward_pts_m:
            fit = fit_lane_model(
                forward_pts_m,
                offset_pts_m,
                self.lane_reference_distance,
                min_linear_span_m=self.fit_min_linear_span,
                min_quadratic_points=self.fit_min_quadratic_points,
                min_quadratic_span_m=self.fit_min_quadratic_span,
                outlier_threshold_m=self.fit_outlier_threshold,
            )

        valid_lane = (
            fit is not None
            and fit.degree >= LaneInfo.FIT_LINEAR
            and fit.confidence >= self.fit_min_confidence)
        center_offset = fit.center_offset if fit is not None else 0.0
        heading_error = fit.heading_error if fit is not None else 0.0
        curvature = fit.curvature if fit is not None else 0.0
        fit_degree = fit.degree if fit is not None else LaneInfo.FIT_CONSTANT
        fit_sample_count = fit.sample_count if fit is not None else 0
        model_confidence = fit.confidence if fit is not None else 0.0
        observed_min = self.lane_reference_distance
        observed_max = self.lane_reference_distance
        if fit is not None:
            half_slice_depth = 0.5 * BEV_H * self.m_per_px / self.fit_slice_count
            bev_observed_min = self.cam_forward_offset + self.x_min
            bev_observed_max = self.cam_forward_offset + self.x_max
            observed_min = max(
                bev_observed_min, fit.observed_min_distance - half_slice_depth)
            observed_max = min(
                bev_observed_max, fit.observed_max_distance + half_slice_depth)

        near_center_offset = (
            -(near_x - car_center) * self.m_per_px if near_valid else center_offset)
        # Komşu şeritler paralel kabul edilir; near bant ölçümü sabit mesaj referansına taşınır.
        neighbor_reference_shift = center_offset - near_center_offset

        # Komsu serit tespiti: near bandin (hint'siz) sol/sag sinir cizgileri zaten mevcut
        # seridin sinirlaridir; bunlarin bir serit-genisligi otesinde ikinci bir cizgi
        # ariyoruz - bulunursa o yonde bir komsu serit var demektir (LaneKeepingCritic'teki
        # serit tercihi icin, bkz. rt_planning::LaneKeepingCritic).
        near_band = lane_mask[240:480, :]
        near_histogram = np.sum(near_band, axis=0).astype(np.int64)
        near_band_height = 480 - 240
        near_midpoint = BEV_W // 2
        near_left_x = self._window_peak_px(near_histogram, 0, near_midpoint, near_band_height)
        near_right_x = self._window_peak_px(
            near_histogram, near_midpoint, BEV_W, near_band_height)

        right_lane_center_px = None
        if near_right_x is not None:
            right_lane_center_px = self._outer_lane_center_px(
                near_histogram, near_right_x, 1.0, near_band_height)
        left_lane_center_px = None
        if near_left_x is not None:
            left_lane_center_px = self._outer_lane_center_px(
                near_histogram, near_left_x, -1.0, near_band_height)

        if valid_lane and near_valid and right_lane_center_px is not None:
            right_lane_offset_raw = (
                -(right_lane_center_px - car_center) * self.m_per_px
                + neighbor_reference_shift)
            if self.right_lane_was_valid and self.smoothed_right_lane_offset_m is not None:
                self.smoothed_right_lane_offset_m = (
                    self.ema_alpha * right_lane_offset_raw
                    + (1 - self.ema_alpha) * self.smoothed_right_lane_offset_m)
            else:
                self.smoothed_right_lane_offset_m = right_lane_offset_raw
            right_lane_offset = self.smoothed_right_lane_offset_m
            right_lane_valid = True
        else:
            right_lane_offset = 0.0
            right_lane_valid = False
        self.right_lane_was_valid = right_lane_valid

        if valid_lane and near_valid and left_lane_center_px is not None:
            left_lane_offset_raw = (
                -(left_lane_center_px - car_center) * self.m_per_px
                + neighbor_reference_shift)
            if self.left_lane_was_valid and self.smoothed_left_lane_offset_m is not None:
                self.smoothed_left_lane_offset_m = (
                    self.ema_alpha * left_lane_offset_raw
                    + (1 - self.ema_alpha) * self.smoothed_left_lane_offset_m)
            else:
                self.smoothed_left_lane_offset_m = left_lane_offset_raw
            left_lane_offset = self.smoothed_left_lane_offset_m
            left_lane_valid = True
        else:
            left_lane_offset = 0.0
            left_lane_valid = False
        self.left_lane_was_valid = left_lane_valid

        lane_msg = LaneInfo()
        lane_msg.header.stamp = msg.header.stamp
        lane_msg.header.frame_id = 'base_link'
        lane_msg.reference_distance = self.lane_reference_distance
        lane_msg.center_offset = center_offset
        lane_msg.heading_error = heading_error
        lane_msg.curvature = curvature
        lane_msg.fit_degree = fit_degree
        lane_msg.sample_count = fit_sample_count
        lane_msg.observed_min_distance = observed_min
        lane_msg.observed_max_distance = observed_max
        lane_msg.model_confidence = model_confidence
        lane_msg.valid = valid_lane
        lane_msg.right_lane_offset = right_lane_offset
        lane_msg.right_lane_valid = right_lane_valid
        lane_msg.left_lane_offset = left_lane_offset
        lane_msg.left_lane_valid = left_lane_valid
        self.lane_pub.publish(lane_msg)

        if output is not None:
            error_px = self.smoothed_lane_center - car_center
            if not valid_lane:
                color = (0, 0, 255)     # kirmizi: tespit yok
            elif abs(error_px) * self.m_per_px < 0.15:
                color = (0, 255, 0)     # yesil: merkezde
            else:
                color = (0, 255, 255)   # sari: sapma var

            cv2.line(output, (int(car_center), 0), (int(car_center), BEV_H), (0, 0, 255), 2)
            cv2.circle(output, (int(self.smoothed_lane_center), 400), 12, color, -1)
            cv2.line(output, (int(car_center), 400),
                     (int(self.smoothed_lane_center), 400), color, 3)
            if near_valid:
                cv2.circle(output, (int(near_x), 360), 8, (255, 0, 0), -1)
            if mid_valid:
                cv2.circle(output, (int(mid_x), 180), 8, (255, 255, 0), -1)
            if far_valid:
                cv2.circle(output, (int(far_x), 60), 8, (255, 0, 255), -1)
            for point in fit_debug_points:
                cv2.circle(output, point, 3, (0, 165, 255), -1)
            cv2.putText(
                output,
                f'fit={fit_degree} n={fit_sample_count} conf={model_confidence:.2f}',
                (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)

            debug_msg = self.bridge.cv2_to_imgmsg(output, "bgr8")
            debug_msg.header = msg.header
            self.debug_pub.publish(debug_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
