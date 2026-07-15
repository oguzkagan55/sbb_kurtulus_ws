import cv2
from lane_mask import build_lane_mask, LaneMaskConfig
import numpy as np


def _config(mode='otsu'):
    return LaneMaskConfig(
        lightness_threshold_mode=mode,
        blur_kernel_px=5,
        adaptive_block_size_px=51,
        adaptive_c=-5.0,
        yellow_hue_min=15,
        yellow_hue_max=40,
        yellow_saturation_min=80,
        yellow_lightness_min=40,
        max_line_width_px=48,
        sobel_kernel_px=3,
        sobel_dilate_kernel_px=7,
        morphology_open_kernel_px=3,
        morphology_close_kernel_px=5,
    )


def _column_fill(mask, x0, x1):
    return cv2.countNonZero(mask[:, x0:x1]) / float(mask[:, x0:x1].size)


def test_shadowed_white_line_is_found_below_old_fixed_threshold():
    image = np.full((240, 320, 3), 45, dtype=np.uint8)
    cv2.rectangle(image, (154, 0), (166, 239), (125, 125, 125), -1)

    result = build_lane_mask(image, _config())

    assert result.lightness_threshold < 125
    assert _column_fill(result.mask, 150, 171) > 0.35


def test_dim_yellow_line_is_recovered_by_hls_saturation():
    image = np.full((240, 320, 3), 145, dtype=np.uint8)
    cv2.rectangle(image, (154, 0), (166, 239), (0, 110, 110), -1)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    assert int(gray[100, 160]) < 150

    result = build_lane_mask(image, _config())

    assert _column_fill(result.mask, 150, 171) > 0.35


def test_sobel_x_rejects_horizontal_crosswalk_but_keeps_lane():
    image = np.full((240, 320, 3), 55, dtype=np.uint8)
    cv2.rectangle(image, (74, 0), (86, 239), (220, 220, 220), -1)
    for y in range(35, 210, 35):
        cv2.rectangle(image, (110, y), (300, y + 12), (220, 220, 220), -1)

    result = build_lane_mask(image, _config())

    lane_pixels = cv2.countNonZero(result.mask[:, 68:93])
    crosswalk_pixels = cv2.countNonZero(result.mask[:, 120:290])
    assert lane_pixels > 1000
    assert crosswalk_pixels < lane_pixels * 0.25


def test_wide_bright_reflection_is_rejected_but_lane_is_kept():
    image = np.full((240, 320, 3), 55, dtype=np.uint8)
    cv2.rectangle(image, (64, 0), (76, 239), (220, 220, 220), -1)
    cv2.rectangle(image, (150, 20), (260, 220), (235, 235, 235), -1)

    result = build_lane_mask(image, _config())

    assert _column_fill(result.mask, 60, 81) > 0.35
    assert cv2.countNonZero(result.mask[:, 145:266]) == 0


def test_invalid_bev_border_does_not_become_a_lane_edge():
    image = np.full((240, 320, 3), 80, dtype=np.uint8)
    valid = np.zeros((240, 320), dtype=np.uint8)
    valid[:, 60:260] = 255
    image[:, :60] = 0
    image[:, 260:] = 0

    result = build_lane_mask(image, _config(), valid)

    assert cv2.countNonZero(result.mask) == 0


def test_adaptive_mode_handles_two_different_asphalt_brightness_regions():
    image = np.full((240, 320, 3), 40, dtype=np.uint8)
    image[:, 160:] = 150
    cv2.rectangle(image, (74, 0), (86, 239), (105, 105, 105), -1)
    cv2.rectangle(image, (234, 0), (246, 239), (220, 220, 220), -1)

    result = build_lane_mask(image, _config('adaptive'))

    assert _column_fill(result.mask, 70, 91) > 0.30
    assert _column_fill(result.mask, 230, 251) > 0.30
