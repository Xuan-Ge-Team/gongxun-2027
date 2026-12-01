"""三工位同帧几何：空爪观察建立比例，持料遮挡目标工位时估计中心。

这是离线/台架候选，仅计算图像几何，不发串口、不控制电机。
one/two/three 是三个物理工位，传入前须由现有识别器确认同一帧的身份。
每次到新工位都用空爪三环重新建立参考，不保存场地像素坐标。
相机透视改变会改变比例，必须用现场空爪/持料数据验证其适用范围。
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class RingAnchorReference:
    source_session: int
    frame_id: int
    along: float
    normal: float
    initial_span: float
    side_area_ratio: float | None
    target_slot: int
    anchor_slots: tuple[int, int]


@dataclass(frozen=True)
class RingAnchorEstimate:
    source_session: int
    frame_id: int
    target_xy: tuple[float, float]
    held_xy: tuple[float, float] | None
    error_xy: tuple[float, float] | None
    span_ratio: float
    projective_scale_used: bool


def _point(point):
    if point is None or len(point) != 2:
        raise ValueError("需要同一帧内有效的二维中心")
    try:
        x, y = float(point[0]), float(point[1])
    except (TypeError, ValueError) as exc:
        raise ValueError("圆心必须是数字") from exc
    if not math.isfinite(x) or not math.isfinite(y):
        raise ValueError("圆心必须是有限值")
    return x, y


def _pair(one, three):
    x1, y1 = _point(one)
    x3, y3 = _point(three)
    vx, vy = x3 - x1, y3 - y1
    norm2 = vx * vx + vy * vy
    if norm2 <= 1.0:
        raise ValueError("两侧工位重合或间距不足")
    return (x1, y1), (vx, vy), norm2


def _area_ratio(one_area, three_area):
    if one_area is None and three_area is None:
        return None
    if one_area is None or three_area is None:
        raise ValueError("两侧面积必须同帧同时提供")
    a, b = float(one_area), float(three_area)
    if not math.isfinite(a) or not math.isfinite(b) or a <= 0 or b <= 0:
        raise ValueError("两侧面积必须为有限正数")
    result = a / b
    if not math.isfinite(result) or result <= 0:
        raise ValueError("两侧面积比无效")
    return result


def reference_from_three(one, two, three, *, source_session, frame_id,
                         target_slot=2, station_areas=None):
    """以空爪同一帧的三个工位建立目标工位相对另两工位的局部比例。"""
    if source_session <= 0 or frame_id <= 0:
        raise ValueError("帧会话和帧号必须有效")
    if target_slot not in (1, 2, 3):
        raise ValueError("目标工位必须为1、2或3")
    points = (one, two, three)
    anchors = {1: (2, 3), 2: (1, 3), 3: (1, 2)}[target_slot]
    (x1, y1), (vx, vy), norm2 = _pair(points[anchors[0]-1], points[anchors[1]-1])
    x2, y2 = _point(points[target_slot-1])
    dx, dy = x2 - x1, y2 - y1
    along = (dx * vx + dy * vy) / norm2
    normal = (vx * dy - vy * dx) / norm2
    if ((target_slot == 1 and along >= 0.0) or
        (target_slot == 2 and not 0.0 < along < 1.0) or
        (target_slot == 3 and along <= 1.0)):
        raise ValueError("三个工位的几何顺序不一致")
    if station_areas is None:
        area_ratio = None
    elif len(station_areas) == 3:
        area_ratio = _area_ratio(station_areas[anchors[0]-1], station_areas[anchors[1]-1])
    else:
        raise ValueError("工位面积必须提供三个位置")
    return RingAnchorReference(int(source_session), int(frame_id), along, normal,
                               math.sqrt(norm2), area_ratio, target_slot, anchors)


def estimate_from_sides(reference, anchor_a, anchor_b, held_xy=None, *, source_session, frame_id,
                        anchor_a_area=None, anchor_b_area=None):
    """按当前同帧两个可见工位重建目标中心及相对持料中心的误差。

    调用方必须保证两侧及 held_xy 来自同一未裁切/同处理域图像，且遮挡、
    误检和工位身份已检查；此函数不把未见/裁切出的目标伪装为成功识别。
    """
    if not isinstance(reference, RingAnchorReference):
        raise ValueError("缺少空爪三工位参考")
    if source_session != reference.source_session or frame_id <= reference.frame_id:
        raise ValueError("当前帧必须来自同一相机会话且新于参考帧")
    (x1, y1), (vx, vy), norm2 = _pair(anchor_a, anchor_b)
    area_ratio = _area_ratio(anchor_a_area, anchor_b_area)
    along = reference.along
    used_scale = reference.side_area_ratio is not None and area_ratio is not None
    if used_scale:
        # 同尺寸平面圆的投影面积约随透视分母的三次方变化；用空爪
        # 两侧面积比消去相机/检测器的固定比例，再估计中间投影比例。
        # 这是局部近似，椭圆被遮挡、裁切或大小不同不得当作实测真值。
        ratio_change = math.exp(math.log(area_ratio / reference.side_area_ratio) / 3.0)
        # 物理工位等间距：目标在两参照之间、前一个或后一个。
        physical_t = {1: -1.0, 2: 0.5, 3: 2.0}[reference.target_slot]
        initial_w_ratio = along * (1.0 - physical_t) / (physical_t * (1.0 - along))
        w_ratio = initial_w_ratio * ratio_change
        denominator = 1.0 + (w_ratio - 1.0) * physical_t
        if abs(denominator) < 1e-9:
            raise ValueError("透视几何退化，无法估计目标")
        along = physical_t * w_ratio / denominator
    x = x1 + along * vx - reference.normal * vy
    y = y1 + along * vy + reference.normal * vx
    held = _point(held_xy) if held_xy is not None else None
    error = (x - held[0], y - held[1]) if held is not None else None
    return RingAnchorEstimate(int(source_session), int(frame_id), (x, y), held,
                              error, math.sqrt(norm2) / reference.initial_span,
                              used_scale)


def reference_from_triple(observation, *, source_session, frame_id, target_slot=2):
    """把现有三工位几何内核的空爪同帧结果作为参考。"""
    if not observation.full_triple or len(observation.rings) != 3:
        raise ValueError("空爪参考必须包含三个已识别工位")
    by_identity = {ring.identity: ring for ring in observation.rings}
    if set(by_identity) != {"one", "two", "three"}:
        raise ValueError("三个工位身份不完整或重复")
    rings = [by_identity[name] for name in ("one", "two", "three")]
    return reference_from_three(*(ring.center_px for ring in rings),
        source_session=source_session, frame_id=frame_id, target_slot=target_slot,
        station_areas=tuple(ring.major_axis_px * ring.minor_axis_px for ring in rings))


def estimate_from_matched_observations(reference, detections, candidates, held_xy=None,
                                       *, source_session, frame_id, frame_shape):
    """将同帧YOLO工位身份与椭圆候选匹配；每个锚点必须唯一且完整。"""
    height, width = int(frame_shape[0]), int(frame_shape[1])
    matched = []
    used = set()
    for station in reference.anchor_slots:
        targets = [d for d in detections if d.get("tc") == station]
        if len(targets) != 1:
            raise ValueError("锚点工位未检出或身份不唯一")
        detection = targets[0]
        center = _point((detection.get("raw_cx"), detection.get("raw_cy")))
        radius = float(detection.get("radius", 0))
        if not math.isfinite(radius) or radius <= 0:
            raise ValueError("锚点半径无效")
        if (center[0] - radius <= 0 or center[1] - radius <= 0 or
            center[0] + radius >= width or center[1] + radius >= height):
            raise ValueError("锚点贴近图像边缘，可能被裁切")
        choices = [i for i, candidate in enumerate(candidates)
                   if math.dist(_point(candidate.center_px), center) <= radius]
        if len(choices) != 1 or choices[0] in used:
            raise ValueError("锚点与椭圆候选无法唯一匹配")
        used.add(choices[0])
        ring = candidates[choices[0]]
        x, y = _point(ring.center_px)
        major, minor = float(ring.major_axis_px), float(ring.minor_axis_px)
        if not (math.isfinite(major) and math.isfinite(minor) and major > 0 and minor > 0):
            raise ValueError("椭圆尺寸无效")
        if (x - major / 2 <= 0 or y - major / 2 <= 0 or
            x + major / 2 >= width or y + major / 2 >= height):
            raise ValueError("椭圆可能被图像边缘裁切")
        matched.append(ring)
    return estimate_from_sides(reference, matched[0].center_px, matched[1].center_px,
        held_xy, source_session=source_session, frame_id=frame_id,
        anchor_a_area=matched[0].major_axis_px * matched[0].minor_axis_px,
        anchor_b_area=matched[1].major_axis_px * matched[1].minor_axis_px)


def held_center_from_hsv(targets, color_id, *, frame_shape, roi=None):
    """取同帧、点名颜色的唯一完整物料中心；不以固定图心替代。"""
    if color_id not in (1, 2, 3, 4, 5, 6):
        raise ValueError("物料颜色无效")
    candidates = [target for target in targets if target.color_id == color_id]
    if len(candidates) != 1:
        raise ValueError("持料颜色未检出或存在多个候选")
    target = candidates[0]
    x, y, width, height = (int(v) for v in target.bbox)
    frame_h, frame_w = int(frame_shape[0]), int(frame_shape[1])
    rx, ry, rw, rh = roi if roi is not None else (0, 0, frame_w, frame_h)
    if (width <= 0 or height <= 0 or x <= rx or y <= ry or
        x + width >= rx + rw or y + height >= ry + rh):
        raise ValueError("物料可能被ROI或图像边缘裁切")
    cx, cy = _point(target.center)
    if not (x <= cx < x + width and y <= cy < y + height):
        raise ValueError("物料中心与轮廓框不一致")
    return cx, cy


class RingAnchorTracker:
    """复用三环几何核与YOLO身份，生成可回放的观察量，不接动作。

    先在空爪画面调用 capture_reference；持料时对同一原始处理域帧调用
    estimate，detections 和 held_xy 必须均来自该帧。目标/侧环裁切、工位
    身份或持料中心不可靠时由调用方不提交。配置与任务切换由现有视觉进程管理。
    """
    def __init__(self, config, *, source_session, target_slot):
        if source_session <= 0 or target_slot not in (1, 2, 3):
            raise ValueError("相机会话或目标工位无效")
        self.config = config
        self.source_session = int(source_session)
        self.target_slot = int(target_slot)
        self.reference = None
        self.frame_size = None
        self.last_frame_id = None

    def reset(self):
        self.reference = None
        self.frame_size = None
        self.last_frame_id = None

    def capture_reference(self, frame, frame_id):
        import ring_triple_detector as detector
        self.reset()  # 新一轮观察失败时，不得沿用上一轮参考。
        observation = detector.detect_ring_triple(frame, self.config)
        reference = reference_from_triple(observation,
            source_session=self.source_session, frame_id=frame_id,
            target_slot=self.target_slot)
        height, width = frame.shape[:2]
        for ring in observation.rings:
            x, y = _point(ring.center_px)
            half = float(ring.major_axis_px) / 2.0
            if (not math.isfinite(half) or half <= 0 or x - half <= 0 or y - half <= 0 or
                x + half >= width or y + half >= height):
                raise ValueError("空爪工位可能被图像边缘裁切")
        self.reference = reference
        self.frame_size = (int(frame.shape[1]), int(frame.shape[0]))
        self.last_frame_id = int(frame_id)
        return observation

    def estimate(self, frame, detections, held_xy, frame_id):
        import ring_triple_detector as detector
        if self.reference is None or self.frame_size != (int(frame.shape[1]), int(frame.shape[0])):
            raise ValueError("缺少同处理域的空爪参考")
        if frame_id <= self.last_frame_id:
            raise ValueError("当前帧不可重复或倒退")
        candidates = detector.observe_ring_candidates(frame, self.config)
        result = estimate_from_matched_observations(self.reference, detections, candidates,
            held_xy, source_session=self.source_session, frame_id=frame_id,
            frame_shape=frame.shape)
        self.last_frame_id = int(frame_id)
        return result
