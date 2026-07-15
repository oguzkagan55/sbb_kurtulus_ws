import numpy as np

from lane_detector_node import fit_lane_model, LaneDetectorNode


def _fake_self(min_column_fill=0.15, max_peak_width_px=48, half_lane_px=44.0,
               search_radius_px=23.0):
    """LaneDetectorNode.__init__ rclpy Node kurulumu gerektirir; _window_peak_px/
    _outer_lane_center_px/_peak_width yalnizca birkac sayisal ozniteligine bakar -
    __init__'i atlayip bunlari dogrudan set eden gercek bir instance, boylece
    _outer_lane_center_px'in icinden yaptigi self._window_peak_px cagrisi da calisir."""
    instance = object.__new__(LaneDetectorNode)
    instance.min_column_fill = min_column_fill
    instance.max_peak_width_px = max_peak_width_px
    instance.half_lane_px = half_lane_px
    instance.search_radius_px = search_radius_px
    instance.fit_slice_count = 12
    instance.m_per_px = 0.0125
    instance.x_min = 3.0
    instance.cam_forward_offset = 1.5
    return instance


def _line_histogram(width, band_height, line_centers_px, line_width_px=6):
    """band_height satirlik bantta tam-parlak (255) cizgilerden birikimli sutun histogrami
    uretir (gercek _band_lane_center_px akisindaki np.sum(band, axis=0) ile ayni olcek)."""
    histogram = np.zeros(width, dtype=np.int64)
    for center in line_centers_px:
        lo = max(0, int(center - line_width_px / 2))
        hi = min(width, int(center + line_width_px / 2))
        histogram[lo:hi] = band_height * 255
    return histogram


def test_window_peak_px_finds_line_within_window():
    fake_self = _fake_self()
    band_height = 240
    histogram = _line_histogram(640, band_height, [500])

    peak = LaneDetectorNode._window_peak_px(fake_self, histogram, 400, 600, band_height)

    assert peak is not None
    assert abs(peak - 500) <= 5


def test_window_peak_px_returns_none_when_below_fill_threshold():
    fake_self = _fake_self()
    band_height = 240
    histogram = np.zeros(640, dtype=np.int64)

    peak = LaneDetectorNode._window_peak_px(fake_self, histogram, 400, 600, band_height)

    assert peak is None


def test_window_peak_px_rejects_wide_blob():
    fake_self = _fake_self()
    band_height = 240
    # 300 px genislik max_peak_width_px=48'i acikca asiyor - kaldirim adasi/genis yansima gibi.
    histogram = _line_histogram(640, band_height, [500], line_width_px=300)

    peak = LaneDetectorNode._window_peak_px(fake_self, histogram, 400, 600, band_height)

    assert peak is None


def test_outer_lane_center_px_finds_neighboring_lane():
    # Mevcut seridin sag siniri (320) ve bir serit-genisligi (2*44=88) otede komsu seridin
    # sag siniri (408) - iki cizgili senaryo, 2 seritli yol.
    fake_self = _fake_self(half_lane_px=44.0, search_radius_px=23.0)
    band_height = 240
    boundary_x = 320
    outer_x = 408
    histogram = _line_histogram(640, band_height, [boundary_x, outer_x])

    center = LaneDetectorNode._outer_lane_center_px(
        fake_self, histogram, boundary_x, 1.0, band_height)

    assert center is not None
    assert abs(center - (boundary_x + outer_x) / 2.0) <= 5


def test_outer_lane_center_px_returns_none_when_road_ends():
    # Sadece mevcut seridin siniri var, otede baska cizgi yok - tek seritli yol, komsu
    # serit iddia edilmemeli.
    fake_self = _fake_self(half_lane_px=44.0, search_radius_px=23.0)
    band_height = 240
    boundary_x = 320
    histogram = _line_histogram(640, band_height, [boundary_x])

    center = LaneDetectorNode._outer_lane_center_px(
        fake_self, histogram, boundary_x, 1.0, band_height)

    assert center is None


def test_lane_model_uses_one_fixed_base_link_reference():
    fit = fit_lane_model(
        [6.0, 8.0], [1.0, 2.0], reference_distance_m=6.0)

    assert fit.degree == 1
    assert abs(fit.center_offset - 1.0) < 1e-6
    assert abs(fit.heading_error - np.arctan(0.5)) < 1e-6
    assert fit.curvature == 0.0


def test_lane_model_single_spatial_sample_is_constant_and_not_directional():
    fit = fit_lane_model([5.0], [0.4], reference_distance_m=6.0)

    assert fit.degree == 0
    assert fit.sample_count == 1
    assert fit.center_offset == 0.4
    assert fit.heading_error == 0.0
    assert fit.curvature == 0.0


def test_lane_model_curvature_and_heading_are_evaluated_at_reference():
    forward = [4.0, 5.0, 6.0, 7.0, 8.0]
    offsets = [0.2 * x * x for x in forward]

    fit = fit_lane_model(
        forward, offsets, reference_distance_m=6.0)

    expected_slope = 0.4 * 6.0
    expected_curvature = 0.4 / (1.0 + expected_slope ** 2) ** 1.5
    assert fit.degree == 2
    assert abs(fit.center_offset - 7.2) < 1e-6
    assert abs(fit.heading_error - np.arctan(expected_slope)) < 1e-6
    assert abs(fit.curvature - expected_curvature) < 1e-6


def test_lane_model_rejects_one_neighbor_lane_jump():
    forward = np.arange(4.5, 10.1, 0.5)
    offsets = 0.08 * np.square(forward - 6.0) + 0.1 * (forward - 6.0) - 0.2
    offsets[7] += 2.0

    fit = fit_lane_model(forward, offsets, reference_distance_m=6.0)

    assert fit.degree == 2
    assert fit.sample_count == len(forward) - 1
    assert fit.confidence > 0.85
    assert abs(fit.center_offset + 0.2) < 1e-6
    assert abs(fit.heading_error - np.arctan(0.1)) < 1e-6


def test_dense_slices_keep_curve_when_coarse_mid_and_far_regions_are_empty():
    fake_self = _fake_self(half_lane_px=140.0, search_radius_px=72.0)
    mask = np.zeros((480, 640), dtype=np.uint8)
    edges = np.linspace(0, 480, fake_self.fit_slice_count + 1, dtype=np.int32)
    for index in range(6, 12):
        y0 = int(edges[index])
        y1 = int(edges[index + 1])
        forward_px = 480.0 - (y0 + y1) / 2.0
        center = int(320.0 + 0.0015 * forward_px ** 2)
        for boundary in (center - 140, center + 140):
            mask[y0:y1, boundary - 3:boundary + 3] = 255

    forward, offsets, _ = LaneDetectorNode._lane_center_samples(
        fake_self, mask, initial_hint=320.0)
    fit = fit_lane_model(forward, offsets, reference_distance_m=6.0)

    assert len(forward) == 6
    assert fit.degree == 2
    assert fit.sample_count == 6
    assert fit.curvature < 0.0
