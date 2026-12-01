#!/usr/bin/env python3
"""单帧 HSV 物料检测内核（离线可独立调用）。

移植出处（许可未声明；保留作者与来源，不作为我方原创）：
- 来源仓库: https://gitee.com/linsen06/cyqm_vision_gongxun
- 固定提交: ccb55c4939b75e0f658300c9201f09ef86e4e00d
- 源文件:   code/material_pickup_detector.py
  sha256 = f1fc235dc80d54bb8e50bbf8976aebfad750fcec6a4fbfb15a5ae23571209867

复用的源实现：
- MaterialRegion 数据结构（字段逐字保持）；
- _scaled_kernel 的奇数核缩放；
- _find_regions 的 HSV→形态学(开/闭)→轮廓→面积/尺寸/长宽比/实心度/
  占框比筛选→矩中心 流程，轮廓与中心已还原到整帧像素系；
- 几何质量分数公式 max(0, min(1, 0.55*solidity + 0.45*min(1, extent/0.75)))。

明确不移植（对方流程不进入我方链路）：
- _assign_slots / _update_motion / detect 的固定 left/right/down 三槽位
  归属与"先见转动再等停"低速确认流程——连续过窗仍按我方既有逐帧
  感知/跟随执行；固定抓取区与 95mm/75mm 几何数值不进入我方配置。

本模块相对源文件的具体改动：
1. 配置来自我方合并后的 material_hsv.json（hsv_calibration 校验，
   require_fitted：六色阈值未完成取样标定时明确拒绝）。
2. 新增对外接口 detect(frame) -> List[Target]，
   Target 字段 = name/area/center/bbox/contour/score（附 color_id），
   bbox 为整帧 (x, y, w, h)，center 为整帧 (cx, cy) 浮点像素。
3. 分数公式提取为纯函数 geometry_score：输入（solidity/extent）要求
   有限，NaN/Inf 明确报错，绝不以恒定 1 兜底。
4. 结果保持源实现的 (color_id, center_x, center_y) 排序；若调用方需要
   按面积降序，由消费侧自行排序。
5. Target 新增 blob_mask 字段：该候选在缩放形态学掩膜上的 bbox
   裁剪，最近邻恢复到原图 bbox 尺寸（shape == (bbox_h, bbox_w)），供
   顶面内轮廓提取路径使用——保留真实 blob 掩膜子图而非填满矩形。
   MaterialRegion 保持源字段不变，blob_mask 在 _find_regions 内随候选提取、成对返回。

导入本模块无相机/串口/窗口/线程副作用。
"""

from __future__ import annotations

from dataclasses import dataclass, fields
import math

import cv2
import numpy as np

from hsv_calibration import (
    ColorCalibrationError,
    make_all_color_masks,
    make_color_mask,
    validate_hsv_profile,
)


COLOR_NAMES = {
    0: "empty",
    1: "red",
    2: "yellow",
    3: "blue",
    4: "green",
    5: "black",
    6: "light_blue",
}


class MaterialPickupError(ValueError):
    """物料检测输入或运行条件不满足要求（配置错误由 ColorCalibrationError 表达）。"""


@dataclass(frozen=True)
class MaterialRegion:
    """一件通过颜色和形状过滤的物料（移植自源，字段逐字保持）。"""

    color_id: int
    name: str
    center_x_px: float
    center_y_px: float
    area_px: float
    confidence: float
    bounding_box: tuple[int, int, int, int]
    contour: object


@dataclass(frozen=True)
class Target:
    """对外单帧目标。"""

    name: str
    area: float
    center: tuple[float, float]
    bbox: tuple[int, int, int, int]
    contour: object
    score: float
    color_id: int
    blob_mask: object = None


def geometry_score(solidity: float, extent: float) -> float:
    """移植源实现的几何质量分数；输入要求有限，不填恒定 1 兜底。

    score = max(0, min(1, 0.55*solidity + 0.45*min(1, extent/0.75)))
    这是几何质量，不是颜色正确概率。
    """

    for label, value in (("solidity", solidity), ("extent", extent)):
        if not math.isfinite(float(value)):
            raise MaterialPickupError(
                f"几何质量分数输入{label}必须为有限数值，得到{value}"
            )
    return max(0.0, min(
        1.0,
        0.55 * float(solidity) + 0.45 * min(1.0, float(extent) / 0.75),
    ))


class HsvMaterialDetector:
    """单帧六色物料检测内核（无跨帧状态、无槽位归属、无等停流程）。"""

    def __init__(self, profile: dict):
        self.profile = validate_hsv_profile(profile, require_fitted=True)
        processing = self.profile["processing"]
        if processing["width"] is None or processing["height"] is None:
            raise ColorCalibrationError(
                "processing.width/height未记录，请先用标定工具保存实际处理尺寸"
            )
        if self.profile["roi"] is None:
            raise ColorCalibrationError("roi未配置，物料检测拒绝运行")
        self.color_config = self.profile

    @staticmethod
    def _scaled_kernel(full_size: int, scale: float) -> int:
        """按处理缩放折算形态学核尺寸并保持奇数（移植自源，逐行保持）。"""

        value = max(1, int(round(full_size * scale)))
        return value if value % 2 else value + 1

    def _find_regions(self, frame: np.ndarray, color_id=None, roi=None) -> tuple[tuple[MaterialRegion, object], ...]:
        """HSV→形态学→轮廓→形状筛选→矩中心（移植自源 _find_regions 流程）。

        与源的差异（改动 5）：每个入选候选连同其 bbox 对齐的掩膜子图
        （原图尺寸口径）成对返回，供顶面内轮廓路径使用；排序键不变。
        """

        detection = self.profile["detection"]
        workspace = self.profile["roi"] if roi is None else roi
        x0, y0 = workspace["x"], workspace["y"]
        width, height = workspace["width"], workspace["height"]
        cropped = frame[y0:y0 + height, x0:x0 + width]
        scale = float(detection["processing_scale"])
        if scale < 1.0:
            working = cv2.resize(
                cropped, None, fx=scale, fy=scale,
                interpolation=cv2.INTER_AREA,
            )
        else:
            working = cropped
        # 254 持料对心已点名颜色：只算该颜色，结果与全六色后筛选相同。
        masks = (make_all_color_masks(working, self.color_config) if color_id is None
                 else {color_id: make_color_mask(working, color_id, self.color_config)})
        open_size = self._scaled_kernel(
            int(detection["open_kernel_px"]), scale
        )
        close_size = self._scaled_kernel(
            int(detection["close_kernel_px"]), scale
        )
        open_kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (open_size, open_size)
        )
        close_kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (close_size, close_size)
        )

        candidates = []
        scale_area = scale * scale
        for color_id, raw_mask in masks.items():
            mask = cv2.morphologyEx(
                raw_mask, cv2.MORPH_OPEN, open_kernel
            )
            mask = cv2.morphologyEx(
                mask, cv2.MORPH_CLOSE, close_kernel
            )
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )
            for contour in contours:
                working_area = float(cv2.contourArea(contour))
                area = working_area / scale_area
                if not (
                    float(detection["minimum_area_px"]) <= area
                    <= float(detection["maximum_area_px"])
                ):
                    continue
                bx, by, bw, bh = cv2.boundingRect(contour)
                full_width, full_height = bw / scale, bh / scale
                if (
                    min(full_width, full_height)
                    < float(detection["minimum_dimension_px"])
                    or max(full_width, full_height)
                    > float(detection["maximum_dimension_px"])
                ):
                    continue
                aspect = max(full_width, full_height) / max(
                    1.0, min(full_width, full_height)
                )
                if aspect > float(detection["maximum_aspect_ratio"]):
                    continue
                hull_area = float(cv2.contourArea(cv2.convexHull(contour)))
                if hull_area <= 0.0:
                    continue
                solidity = working_area / hull_area
                extent = working_area / max(1.0, float(bw * bh))
                if (
                    solidity < float(detection["minimum_solidity"])
                    or extent < float(detection["minimum_extent"])
                ):
                    continue
                moments = cv2.moments(contour)
                if abs(moments["m00"]) < 1e-6:
                    continue
                local_x = float(moments["m10"] / moments["m00"]) / scale
                local_y = float(moments["m01"] / moments["m00"]) / scale
                center_x, center_y = local_x + x0, local_y + y0
                full_contour = np.rint(
                    contour.astype(np.float32) / scale
                ).astype(np.int32)
                full_contour += np.asarray([[[x0, y0]]], dtype=np.int32)
                confidence = geometry_score(solidity, extent)
                region = MaterialRegion(
                    color_id=int(color_id), name=COLOR_NAMES[int(color_id)],
                    center_x_px=center_x, center_y_px=center_y,
                    area_px=area, confidence=confidence,
                    bounding_box=(
                        int(round(bx / scale + x0)),
                        int(round(by / scale + y0)),
                        int(round(full_width)), int(round(full_height)),
                    ),
                    contour=full_contour,
                )
                candidates.append((region, self._blob_mask_subimage(
                    mask, (bx, by, bw, bh), scale)))
        ordered = sorted(
            candidates,
            key=lambda pair: (pair[0].color_id, pair[0].center_x_px,
                              pair[0].center_y_px),
        )
        return tuple(ordered)

    @staticmethod
    def _blob_mask_subimage(mask: np.ndarray, box_working: tuple[int, int, int, int],
                            scale: float) -> np.ndarray:
        """候选的 bbox 对齐掩膜子图（原图尺寸口径）。

        检测在 processing_scale 缩放图上进行；这里裁剪该候选在缩放形态学
        掩膜上的 bbox，再以最近邻恢复到原图 bbox 尺寸，保证
        ``blob_mask.shape[:2] == (bbox_h, bbox_w)``——即
        material_align.extract_top_surface_center 的几何契约守卫。最近邻
        不产生灰阶过渡，洞（顶面内轮廓）保持二值可见；不用填满矩形冒充顶面。
        """

        bx, by, bw, bh = (int(v) for v in box_working)
        crop = mask[by:by + bh, bx:bx + bw]
        target_w = max(1, int(round(bw / scale)))
        target_h = max(1, int(round(bh / scale)))
        if crop.size == 0:
            return np.zeros((target_h, target_w), dtype=np.uint8)
        return cv2.resize(crop, (target_w, target_h),
                          interpolation=cv2.INTER_NEAREST)

    @staticmethod
    def _to_target(region: MaterialRegion, blob_mask: object = None) -> Target:
        return Target(
            name=region.name,
            area=region.area_px,
            center=(region.center_x_px, region.center_y_px),
            bbox=region.bounding_box,
            contour=region.contour,
            score=region.confidence,
            color_id=region.color_id,
            blob_mask=blob_mask,
        )

    def detect(self, frame: np.ndarray, *, roi=None) -> list[Target]:
        """处理一张整帧 BGR 图像，返回单帧目标列表（无跨帧状态）。"""

        return self._detect(frame, roi=roi)

    def detect_color(self, frame: np.ndarray, color_id: int) -> list[Target]:
        """点名颜色的同帧检测，保留该色的所有候选以检查歧义。"""
        if type(color_id) is not int or color_id not in COLOR_NAMES or color_id == 0:
            raise MaterialPickupError("物料颜色必须为1..6")
        return self._detect(frame, color_id)

    def _detect(self, frame: np.ndarray, color_id=None, roi=None) -> list[Target]:

        if frame is None or frame.ndim != 3 or frame.shape[2] != 3:
            raise MaterialPickupError("物料识别要求BGR三通道图像")
        expected = (
            int(self.profile["processing"]["width"]),
            int(self.profile["processing"]["height"]),
        )
        if (frame.shape[1], frame.shape[0]) != expected:
            raise MaterialPickupError(
                f"物料配置适用于{expected[0]}x{expected[1]}，"
                f"当前画面为{frame.shape[1]}x{frame.shape[0]}"
            )
        return [self._to_target(region, blob_mask)
                for region, blob_mask in self._find_regions(frame, color_id, roi)]


TARGET_FIELD_NAMES = tuple(item.name for item in fields(Target))
