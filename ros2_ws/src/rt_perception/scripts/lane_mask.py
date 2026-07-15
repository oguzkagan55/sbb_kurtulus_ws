#!/usr/bin/env python3
"""HLS renk ve Sobel-X doğrulamasıyla BEV şerit maskesi üretir."""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class LaneMaskConfig:
    lightness_threshold_mode: str
    blur_kernel_px: int
    adaptive_block_size_px: int
    adaptive_c: float
    yellow_hue_min: int
    yellow_hue_max: int
    yellow_saturation_min: int
    yellow_lightness_min: int
    max_line_width_px: int
    sobel_kernel_px: int
    sobel_dilate_kernel_px: int
    morphology_open_kernel_px: int
    morphology_close_kernel_px: int


@dataclass(frozen=True)
class LaneMaskResult:
    mask: np.ndarray
    color_mask: np.ndarray
    edge_mask: np.ndarray
    lightness_threshold: float
    gradient_threshold: float


def _require_odd(name, value, minimum):
    if value < minimum or value % 2 == 0:
        raise ValueError(f'{name}, {minimum} veya daha büyük tek sayı olmalı: {value}')


def validate_config(config):
    if config.lightness_threshold_mode not in ('otsu', 'adaptive'):
        raise ValueError(
            'lightness_threshold_mode yalnız "otsu" veya "adaptive" olabilir: '
            f'{config.lightness_threshold_mode}')
    _require_odd('blur_kernel_px', config.blur_kernel_px, 1)
    _require_odd('adaptive_block_size_px', config.adaptive_block_size_px, 3)
    if not 0 <= config.yellow_hue_min <= config.yellow_hue_max <= 179:
        raise ValueError('Sarı hue aralığı 0..179 içinde ve sıralı olmalı')
    if not 0 <= config.yellow_saturation_min <= 255:
        raise ValueError('yellow_saturation_min 0..255 içinde olmalı')
    if not 0 <= config.yellow_lightness_min <= 255:
        raise ValueError('yellow_lightness_min 0..255 içinde olmalı')
    if config.max_line_width_px < 1:
        raise ValueError('max_line_width_px en az 1 olmalı')
    _require_odd('sobel_kernel_px', config.sobel_kernel_px, 1)
    if config.sobel_kernel_px > 31:
        raise ValueError('sobel_kernel_px en fazla 31 olabilir')
    _require_odd('sobel_dilate_kernel_px', config.sobel_dilate_kernel_px, 1)
    _require_odd('morphology_open_kernel_px', config.morphology_open_kernel_px, 1)
    _require_odd('morphology_close_kernel_px', config.morphology_close_kernel_px, 1)


def _masked_otsu(channel, valid_mask):
    samples = channel[valid_mask > 0]
    if samples.size == 0:
        return np.zeros_like(channel), 0.0
    threshold, _ = cv2.threshold(
        samples.reshape(-1, 1), 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
    _, binary = cv2.threshold(channel, threshold, 255, cv2.THRESH_BINARY)
    return cv2.bitwise_and(binary, valid_mask), float(threshold)


def _scaled_gradient(lightness, saturation, kernel_size, valid_mask):
    sobel_l = cv2.Sobel(lightness, cv2.CV_32F, 1, 0, ksize=kernel_size)
    sobel_s = cv2.Sobel(saturation, cv2.CV_32F, 1, 0, ksize=kernel_size)
    gradient = np.maximum(np.abs(sobel_l), np.abs(sobel_s))
    gradient[valid_mask == 0] = 0.0
    maximum = float(np.max(gradient))
    if maximum <= 0.0:
        return np.zeros_like(lightness)
    return np.uint8(np.clip(gradient * (255.0 / maximum), 0, 255))


def _remove_wide_runs(mask, max_width):
    # Yatay açma, her satırda fiziksel şerit genişliğini aşan parlak yüzeyleri bulur;
    # beyaz ve sarı ayrı işlenir ki güneşte beyaza dönen asfalt sarı çizgiyi yutmasın.
    wide_kernel = np.ones((1, max_width + 1), dtype=np.uint8)
    wide_regions = cv2.morphologyEx(mask, cv2.MORPH_OPEN, wide_kernel)
    return cv2.bitwise_and(mask, cv2.bitwise_not(wide_regions))


def build_lane_mask(birds_eye, config, valid_mask=None):
    """BEV BGR görüntüsünden renk adayını ve dikey-kenar doğrulamalı son maskeyi üretir."""
    validate_config(config)
    if birds_eye.ndim != 3 or birds_eye.shape[2] != 3:
        raise ValueError('birds_eye, BGR biçiminde üç kanallı görüntü olmalı')

    height, width = birds_eye.shape[:2]
    if valid_mask is None:
        valid_mask = np.full((height, width), 255, dtype=np.uint8)
    elif valid_mask.shape != (height, width):
        raise ValueError('valid_mask boyutu birds_eye ile aynı olmalı')
    else:
        valid_mask = np.where(valid_mask > 0, 255, 0).astype(np.uint8)

    # Warp sınırındaki yapay siyah-beyaz geçişin Sobel desteği üretmemesi için güvenli iç
    # bölge, kenar destek genişliği kadar daraltılır.
    valid_kernel = np.ones(
        (config.sobel_dilate_kernel_px, config.sobel_dilate_kernel_px), np.uint8)
    valid_inner = cv2.erode(valid_mask, valid_kernel)

    hls = cv2.cvtColor(birds_eye, cv2.COLOR_BGR2HLS)
    _hue, lightness, saturation = cv2.split(hls)
    lightness = cv2.GaussianBlur(
        lightness, (config.blur_kernel_px, config.blur_kernel_px), 0)
    saturation = cv2.GaussianBlur(
        saturation, (config.blur_kernel_px, config.blur_kernel_px), 0)

    if config.lightness_threshold_mode == 'otsu':
        white_mask, lightness_threshold = _masked_otsu(lightness, valid_inner)
    else:
        white_mask = cv2.adaptiveThreshold(
            lightness,
            255,
            cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            cv2.THRESH_BINARY,
            config.adaptive_block_size_px,
            config.adaptive_c,
        )
        white_mask = cv2.bitwise_and(white_mask, valid_inner)
        lightness_threshold = float('nan')

    yellow_mask = cv2.inRange(
        hls,
        np.array([
            config.yellow_hue_min,
            config.yellow_lightness_min,
            config.yellow_saturation_min,
        ], dtype=np.uint8),
        np.array([config.yellow_hue_max, 255, 255], dtype=np.uint8),
    )
    yellow_mask = cv2.bitwise_and(yellow_mask, valid_inner)
    white_mask = _remove_wide_runs(white_mask, config.max_line_width_px)
    yellow_mask = _remove_wide_runs(yellow_mask, config.max_line_width_px)
    color_mask = cv2.bitwise_or(white_mask, yellow_mask)

    gradient = _scaled_gradient(
        lightness, saturation, config.sobel_kernel_px, valid_inner)
    edge_mask, gradient_threshold = _masked_otsu(gradient, valid_inner)
    edge_support = cv2.dilate(edge_mask, valid_kernel)
    mask = cv2.bitwise_and(color_mask, edge_support)

    close_kernel = np.ones(
        (config.morphology_close_kernel_px, config.morphology_close_kernel_px), np.uint8)
    open_kernel = np.ones(
        (config.morphology_open_kernel_px, config.morphology_open_kernel_px), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, close_kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, open_kernel)
    mask = cv2.bitwise_and(mask, valid_inner)

    return LaneMaskResult(
        mask=mask,
        color_mask=color_mask,
        edge_mask=edge_mask,
        lightness_threshold=lightness_threshold,
        gradient_threshold=gradient_threshold,
    )
