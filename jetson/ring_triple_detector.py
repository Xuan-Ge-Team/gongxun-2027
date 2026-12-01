"""三环工位纯图像内核：椭圆观测 → 同心聚类 → 三环排列筛选。

来源与许可声明（不得删改）：
- 移植自创源启明工训视觉仓库（https://gitee.com/linsen06/cyqm_vision_gongxun）
  固定提交 ccb55c4939b75e0f658300c9201f09ef86e4e00d 中的
  ``code/ring_station_detector.py``
  （原文 SHA256 ff8f182f44da835937e5d307463a45aa8400ab3791ddafebb5bcb9a665f4df35）。
- 该副本未附 LICENSE 或许可条款，许可未声明；本文件保留原作者算法出处，
  不声明 MIT/Apache 等授权，不把移植算法表述为我方原创。

本次移植的具体改动（相对源文件）：
- 只移植 ``_find``、``_extract_observations``、``_cluster_observations``、
  ``_select_triple``、``_raw_detection`` 及数据类型 ``_EllipseObservation``、
  ``_RingCandidate``；函数体与源码逐行同源。
- 不移植 ``RingStationDetector``（稳定窗口/ROI 跟踪）、``draw_ring_station_detection``、
  参考圆心 ``reference_centers_px``、``image_to_station_affine`` 与底盘纠偏矩阵
  ``chassis_image_to_motion``：对方固定变换矩阵与
  底盘纠偏量不进入我方链路，本模块只输出单帧直接观测的几何事实。
- 配置子集 ``RingTripleConfig`` 只保留检测必需字段，全部必填、无默认值：
  对方现场阈值/95mm 等几何数值不作为我方默认有效值；JSON 文档校验只含
  geometry/detection 两节。
- 身份映射为我方口径：完整三环按 ``ring1_side``（左右与任务身份的对应，
  属已标定输入）确定端点顺序后映射 one/two/three；三环不全可见时如实返回
  直接观测候选（identity=None），不推算未见侧环。
- 机械适配：``_select_triple`` 中 2D ``np.cross`` 在 NumPy 2.x 已弃用，
  改为等价的显式标量叉积 ``line_x*offset_y - line_y*offset_x``，数值语义不变。
- 导入零副作用：本模块只 import cv2/numpy/标准库，不打开相机、串口、窗口或线程。
"""

from __future__ import annotations

from dataclasses import dataclass
from itertools import combinations
import math
import time

import cv2
import numpy as np


class RingTripleDetectionError(ValueError):
    """三环配置或输入画面无效。"""


@dataclass(frozen=True)
class RingTripleConfig:
    """三环检测门槛与几何口径（全部必填，无默认值）。

    ``center_spacing_mm`` / ``outer_diameter_mm`` 只参与 ``_raw_detection``
    的局部仿射残差指标计算，属调用方标定输入；本模块不提供任何默认值。
    """

    center_spacing_mm: float
    outer_diameter_mm: float
    ring1_side: str
    canny_low: int
    canny_high: int
    min_contour_points: int
    min_minor_axis_px: float
    max_major_axis_px: float
    min_ellipse_aspect: float
    center_cluster_radius_px: float
    diameter_band_gap_px: float
    min_cluster_support: int
    min_diameter_bands: int
    min_station_span_ratio: float
    max_collinearity_error_ratio: float


@dataclass(frozen=True)
class RingObservation:
    """一个直接观测的环：身份仅在完整三环时赋值。"""

    identity: str | None  # 我方映射 one/two/three；部分观测恒为 None
    center_px: tuple[float, float]
    major_axis_px: float
    minor_axis_px: float
    angle_deg: float


@dataclass(frozen=True)
class RingTripleObservation:
    """单帧三环观测结果；不做底盘纠偏，不携带任何固定变换矩阵。"""

    full_triple: bool
    rings: tuple[RingObservation, ...]
    confidence: float = 0.0
    station_yaw_deg: float | None = None
    spacing_12_px: float = 0.0
    spacing_23_px: float = 0.0
    perspective_ratio: float = 0.0
    affine_residual: float = math.inf
    processing_ms: float = 0.0
    detail: str = "尚未识别"


@dataclass
class _EllipseObservation:
    center: np.ndarray
    axes: tuple[float, float]
    angle_deg: float
    major_axis: float
    minor_axis: float


@dataclass
class _RingCandidate:
    center: np.ndarray
    support: int
    diameter_bands: int
    ellipse: _EllipseObservation
    effective_diameter_px: float


def _find(parent, index):
    if parent[index] != index:
        parent[index] = _find(parent, parent[index])
    return parent[index]


def _extract_observations(image, config):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 1.2)
    edges = cv2.Canny(blurred, config.canny_low, config.canny_high)
    contours, _ = cv2.findContours(
        edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE
    )
    observations = []
    for contour in contours:
        if len(contour) < config.min_contour_points:
            continue
        center, axes, angle = cv2.fitEllipse(contour)
        major, minor = max(axes), min(axes)
        if (
            minor < config.min_minor_axis_px
            or major > config.max_major_axis_px
            or minor / major < config.min_ellipse_aspect
        ):
            continue
        observations.append(_EllipseObservation(
            center=np.asarray(center, dtype=np.float64),
            axes=(float(axes[0]), float(axes[1])),
            angle_deg=float(angle),
            major_axis=float(major),
            minor_axis=float(minor),
        ))
    return observations


def _cluster_observations(observations, config):
    parent = list(range(len(observations)))
    for first in range(len(observations)):
        for second in range(first):
            if np.linalg.norm(
                observations[first].center - observations[second].center
            ) <= config.center_cluster_radius_px:
                first_root = _find(parent, first)
                second_root = _find(parent, second)
                if first_root != second_root:
                    parent[second_root] = first_root

    groups = {}
    for index, observation in enumerate(observations):
        groups.setdefault(_find(parent, index), []).append(observation)

    candidates = []
    for group in groups.values():
        diameters = sorted(item.major_axis for item in group)
        bands = []
        for diameter in diameters:
            if not bands or diameter - bands[-1] > config.diameter_band_gap_px:
                bands.append(diameter)
        if (
            len(group) < config.min_cluster_support
            or len(bands) < config.min_diameter_bands
        ):
            continue
        center = np.median(
            np.asarray([item.center for item in group]), axis=0
        )
        effective_diameter = float(np.median(diameters[-min(4, len(diameters)):]))
        center_tolerance = max(6.0, effective_diameter * 0.08)
        centered = [
            item for item in group
            if np.linalg.norm(item.center - center) <= center_tolerance
        ] or group
        outer = max(centered, key=lambda item: item.major_axis)
        candidates.append(_RingCandidate(
            center=center,
            support=len(group),
            diameter_bands=len(bands),
            ellipse=_EllipseObservation(
                center=center.copy(), axes=outer.axes,
                angle_deg=outer.angle_deg, major_axis=outer.major_axis,
                minor_axis=outer.minor_axis,
            ),
            effective_diameter_px=effective_diameter,
        ))
    return candidates


def _select_triple(candidates, image_width, config):
    best = None
    for triple in combinations(candidates, 3):
        points = np.asarray([item.center for item in triple])
        endpoints = max(
            (float(np.linalg.norm(points[a] - points[b])), a, b)
            for a in range(3) for b in range(a)
        )
        span, first_index, third_index = endpoints
        if span < image_width * config.min_station_span_ratio:
            continue
        middle_index = 3 - first_index - third_index
        line = points[third_index] - points[first_index]
        offset = points[middle_index] - points[first_index]
        fraction = float(np.dot(offset, line) / (span * span))
        # 源码此处为 np.cross(line, offset)；NumPy 2.x 弃用 2D cross，
        # 改为等价标量叉积，数值语义不变（见文件头改动说明）。
        perpendicular = abs(
            float(line[0]) * float(offset[1])
            - float(line[1]) * float(offset[0])
        ) / span
        collinearity = perpendicular / span
        if not 0.2 < fraction < 0.8:
            continue
        if collinearity > config.max_collinearity_error_ratio:
            continue

        endpoint_candidates = [triple[first_index], triple[third_index]]
        ring1, ring3 = sorted(
            endpoint_candidates,
            key=lambda item: item.center[0],
            reverse=config.ring1_side == "right",
        )
        ordered = (ring1, triple[middle_index], ring3)
        spacing_12 = float(np.linalg.norm(ordered[1].center - ordered[0].center))
        spacing_23 = float(np.linalg.norm(ordered[2].center - ordered[1].center))
        balance = abs(math.log(spacing_12 / spacing_23))
        support = sum(item.support for item in ordered)
        diameter_penalty = 0.0
        for item, spacing in zip(
            ordered, (spacing_12, (spacing_12 + spacing_23) / 2, spacing_23)
        ):
            ratio = item.effective_diameter_px / spacing
            if ratio < 0.25:
                diameter_penalty += 0.25 - ratio
            elif ratio > 1.10:
                diameter_penalty += ratio - 1.10
        score = 8.0 * collinearity + 0.35 * balance + 2.0 * diameter_penalty - 0.015 * support
        if best is None or score < best[0]:
            best = (score, ordered, collinearity, support)
    return best


def _raw_detection(image, config):
    observations = _extract_observations(image, config)
    candidates = _cluster_observations(observations, config)
    selection = _select_triple(candidates, image.shape[1], config)
    if selection is None:
        return None
    _, ordered, collinearity, _ = selection
    spacing_12 = float(np.linalg.norm(ordered[1].center - ordered[0].center))
    spacing_23 = float(np.linalg.norm(ordered[2].center - ordered[1].center))
    perspective = spacing_12 / spacing_23
    geometry = math.exp(
        -10.0 * collinearity - 0.5 * abs(math.log(perspective))
    )
    support = min(item.support for item in ordered) / 10.0
    bands = min(item.diameter_bands for item in ordered) / 6.0
    confidence = min(1.0, 0.55 * geometry + 0.25 * min(support, 1.0) + 0.20 * min(bands, 1.0))

    # 使用中间环椭圆和三环中心距建立与旧实现一致的局部仿射质量指标。
    image_x_per_mm = (
        ordered[2].center - ordered[0].center
    ) / (2.0 * config.center_spacing_mm)
    outer = ordered[1].ellipse
    theta = math.radians(outer.angle_deg)
    rotation = np.asarray([
        [math.cos(theta), -math.sin(theta)],
        [math.sin(theta), math.cos(theta)],
    ])
    ellipse_shape = rotation @ np.diag([
        (outer.axes[0] * 0.5) ** 2,
        (outer.axes[1] * 0.5) ** 2,
    ]) @ rotation.T
    radius_mm = config.outer_diameter_mm * 0.5
    remaining = ellipse_shape / (radius_mm * radius_mm) - np.outer(
        image_x_per_mm, image_x_per_mm
    )
    eigenvalues = np.linalg.eigvalsh((remaining + remaining.T) * 0.5)
    largest = max(float(eigenvalues[-1]), 0.0)
    residual = (
        abs(float(eigenvalues[0])) / largest if largest > 1e-9 else math.inf
    )
    return {
        "centers": tuple(tuple(float(v) for v in item.center) for item in ordered),
        "ellipses": tuple((
            tuple(float(v) for v in item.ellipse.center),
            tuple(float(v) for v in item.ellipse.axes),
            float(item.ellipse.angle_deg),
        ) for item in ordered),
        "confidence": float(confidence),
        "yaw": math.degrees(math.atan2(
            float(ordered[2].center[1] - ordered[0].center[1]),
            float(ordered[2].center[0] - ordered[0].center[0]),
        )),
        "perspective": float(perspective),
        "residual": float(residual),
    }


# 我方身份映射（冻结口径，同 ring_detect.py 的 one/two/three）：
# ordered[0]→one，ordered[1]→two，ordered[2]→three；端点由 ring1_side 决定。
_TRIPLE_IDENTITIES = ("one", "two", "three")


def _require_bgr(image, message):
    if image is None or image.ndim != 3 or image.shape[2] != 3:
        raise RingTripleDetectionError(message)


def _candidate_to_observation(candidate: _RingCandidate) -> RingObservation:
    return RingObservation(
        identity=None,
        center_px=(float(candidate.center[0]), float(candidate.center[1])),
        major_axis_px=float(candidate.ellipse.major_axis),
        minor_axis_px=float(candidate.ellipse.minor_axis),
        angle_deg=float(candidate.ellipse.angle_deg),
    )


def observe_ring_candidates(image, config) -> tuple[RingObservation, ...]:
    """只返回当前帧直接观测到的环候选，不赋身份、不推算缺失环。

    输出按圆心 X 坐标排序（我方为确定性输出的适配，源码无此排序）。
    """

    _require_bgr(image, "三环检测要求 BGR 彩色图像")
    candidates = _cluster_observations(_extract_observations(image, config), config)
    ordered = sorted(candidates, key=lambda item: float(item.center[0]))
    return tuple(_candidate_to_observation(item) for item in ordered)


def detect_ring_triple(image, config) -> RingTripleObservation:
    """检测一帧：三环完整时返回 one/two/three 身份与几何；不全时返回部分观测。"""

    _require_bgr(image, "三环检测要求 BGR 彩色图像")
    started = time.perf_counter()
    raw = _raw_detection(image, config)
    if raw is not None:
        centers = raw["centers"]
        ellipses = raw["ellipses"]
        rings = tuple(
            RingObservation(
                identity=_TRIPLE_IDENTITIES[index],
                center_px=(float(centers[index][0]), float(centers[index][1])),
                major_axis_px=float(max(ellipses[index][1])),
                minor_axis_px=float(min(ellipses[index][1])),
                angle_deg=float(ellipses[index][2]),
            )
            for index in range(3)
        )
        return RingTripleObservation(
            full_triple=True,
            rings=rings,
            confidence=float(raw["confidence"]),
            station_yaw_deg=float(raw["yaw"]),
            spacing_12_px=float(math.dist(centers[0], centers[1])),
            spacing_23_px=float(math.dist(centers[1], centers[2])),
            perspective_ratio=float(raw["perspective"]),
            affine_residual=float(raw["residual"]),
            processing_ms=(time.perf_counter() - started) * 1000.0,
            detail="三环完整直接观测",
        )

    candidates = observe_ring_candidates(image, config)
    return RingTripleObservation(
        full_triple=False,
        rings=candidates,
        processing_ms=(time.perf_counter() - started) * 1000.0,
        detail=(
            f"仅直接观测到 {len(candidates)} 个环候选，"
            "不满足三环排列，不推算未见侧环"
        ),
    )


def ring_triple_config_from_document(document) -> RingTripleConfig:
    """校验 JSON 文档并构造配置；缺字段/越界一律拒绝，无默认值。"""

    try:
        if not isinstance(document, dict):
            raise RingTripleDetectionError("三环配置根节点必须是对象")
        if int(document["format_version"]) != 1:
            raise RingTripleDetectionError("三环配置版本不受支持")
        geometry = document["geometry"]
        detection = document["detection"]
        config = RingTripleConfig(
            center_spacing_mm=float(geometry["center_spacing_mm"]),
            outer_diameter_mm=float(geometry["outer_diameter_mm"]),
            ring1_side=str(geometry["ring1_side"]),
            canny_low=int(detection["canny_low"]),
            canny_high=int(detection["canny_high"]),
            min_contour_points=int(detection["min_contour_points"]),
            min_minor_axis_px=float(detection["min_minor_axis_px"]),
            max_major_axis_px=float(detection["max_major_axis_px"]),
            min_ellipse_aspect=float(detection["min_ellipse_aspect"]),
            center_cluster_radius_px=float(
                detection["center_cluster_radius_px"]
            ),
            diameter_band_gap_px=float(detection["diameter_band_gap_px"]),
            min_cluster_support=int(detection["min_cluster_support"]),
            min_diameter_bands=int(detection["min_diameter_bands"]),
            min_station_span_ratio=float(
                detection["min_station_span_ratio"]
            ),
            max_collinearity_error_ratio=float(
                detection["max_collinearity_error_ratio"]
            ),
        )
    except RingTripleDetectionError:
        raise
    except (KeyError, TypeError, ValueError, IndexError) as error:
        raise RingTripleDetectionError(
            f"三环配置字段无效：{error}"
        ) from error

    if config.center_spacing_mm <= 0 or config.outer_diameter_mm <= 0:
        raise RingTripleDetectionError("圆环实际尺寸必须大于0")
    if config.ring1_side not in {"left", "right"}:
        raise RingTripleDetectionError("ring1_side 只能是 left 或 right")
    if not 0 < config.canny_low < config.canny_high <= 255:
        raise RingTripleDetectionError("Canny 阈值无效")
    if config.min_contour_points < 3:
        raise RingTripleDetectionError("轮廓点数下限无效")
    if not 0.0 < config.min_ellipse_aspect <= 1.0:
        raise RingTripleDetectionError("椭圆长短轴比例无效")
    if (
        config.min_minor_axis_px <= 0
        or config.max_major_axis_px <= config.min_minor_axis_px
    ):
        raise RingTripleDetectionError("椭圆轴长范围无效")
    if config.center_cluster_radius_px <= 0 or config.diameter_band_gap_px <= 0:
        raise RingTripleDetectionError("聚类参数必须大于0")
    if config.min_cluster_support < 2 or config.min_diameter_bands < 2:
        raise RingTripleDetectionError("同心轮廓支持数门槛过低")
    if not 0.0 < config.min_station_span_ratio < 1.0:
        raise RingTripleDetectionError("工位跨度比例无效")
    if config.max_collinearity_error_ratio <= 0.0:
        raise RingTripleDetectionError("共线误差比例必须大于0")
    return config


def ring_triple_config_to_document(config: RingTripleConfig) -> dict:
    """配置转 JSON 文档（经校验的往返表示）。"""

    checked = ring_triple_config_from_document({
        "format_version": 1,
        "geometry": {
            "center_spacing_mm": config.center_spacing_mm,
            "outer_diameter_mm": config.outer_diameter_mm,
            "ring1_side": config.ring1_side,
        },
        "detection": {
            "canny_low": config.canny_low,
            "canny_high": config.canny_high,
            "min_contour_points": config.min_contour_points,
            "min_minor_axis_px": config.min_minor_axis_px,
            "max_major_axis_px": config.max_major_axis_px,
            "min_ellipse_aspect": config.min_ellipse_aspect,
            "center_cluster_radius_px": config.center_cluster_radius_px,
            "diameter_band_gap_px": config.diameter_band_gap_px,
            "min_cluster_support": config.min_cluster_support,
            "min_diameter_bands": config.min_diameter_bands,
            "min_station_span_ratio": config.min_station_span_ratio,
            "max_collinearity_error_ratio": config.max_collinearity_error_ratio,
        },
    })
    return {
        "format_version": 1,
        "geometry": {
            "center_spacing_mm": checked.center_spacing_mm,
            "outer_diameter_mm": checked.outer_diameter_mm,
            "ring1_side": checked.ring1_side,
        },
        "detection": {
            "canny_low": checked.canny_low,
            "canny_high": checked.canny_high,
            "min_contour_points": checked.min_contour_points,
            "min_minor_axis_px": checked.min_minor_axis_px,
            "max_major_axis_px": checked.max_major_axis_px,
            "min_ellipse_aspect": checked.min_ellipse_aspect,
            "center_cluster_radius_px": checked.center_cluster_radius_px,
            "diameter_band_gap_px": checked.diameter_band_gap_px,
            "min_cluster_support": checked.min_cluster_support,
            "min_diameter_bands": checked.min_diameter_bands,
            "min_station_span_ratio": checked.min_station_span_ratio,
            "max_collinearity_error_ratio": checked.max_collinearity_error_ratio,
        },
    }
