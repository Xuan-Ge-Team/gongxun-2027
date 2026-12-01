#!/usr/bin/env python3
"""六色 HSV 标定内核与 profile 读写。

移植出处（许可未声明；保留作者与来源，不作为我方原创）：
- 来源仓库: https://gitee.com/linsen06/cyqm_vision_gongxun
- 固定提交: ccb55c4939b75e0f658300c9201f09ef86e4e00d
- 源文件:   code/颜色标定.py
  sha256 = 57eb2daa5b150f66b40e92058c32874635039def9594bed0dc0d8045c8d6fada

承接的源实现（方法不变）：多 ROI 取样统计、Hue 圆环展开 + 分位数估计
（estimate_hsv_bounds）、bounds/ranges 双向转换（红色跨 Hue 边界拆两段）、
一次 BGR→HSV 生成六色掩码（make_all_color_masks）、原子保存的配置读写。
六色编号与我方线上一致：红1/黄2/蓝3/绿4/黑5/浅蓝6
（H 0~179、S/V 0~255，分段上下界有序）。

相对源文件的具体改动：
1. 配置 schema 合并为单份 material_hsv.json：新增 processing（处理尺寸/
   矫正设置）、roi、detection（形态学/面积/形状参数）、hsv_bounds_fitted
   段；删除 camera_device 与 calibration_file 必填校验（不得携带作者相机
   路径，也不把作者 1280x720 当我方实测）。
2. 删除作者现场预设 PRESET_BOUNDS（对方现场阈值不得当我方默认值）；
   未取样颜色以全量程中性界 NEUTRAL_BOUNDS 作为滑条初值且 fitted=False，
   检测端（require_fitted）明确拒绝。
3. 每色新增 fitted 位（=该色阈值来自至少 1 次 ROI 取样的分位数估计）；
   hsv_bounds_fitted = 六色全部 fitted。保存配置只表示"阈值已取样拟合"，
   不表示现场验证通过（实际错色/误检需现场对照验证）。
4. _mask_from_hsv 更名为公开的 mask_from_hsv，并新增
   make_color_masks_from_hsv：复用一次 BGR→HSV 的结果为标定预览生成
   六色掩码（跳过未取样颜色），供 color_detection.py 显示多色重叠。
5. validate/load/save 更名为 validate_hsv_profile / load_hsv_profile /
   save_hsv_profile，校验扩展到 processing/roi/detection 段。

导入本模块无相机/串口/窗口/线程副作用；相机只在标定工具 main 入口打开。
"""

from __future__ import annotations

from copy import deepcopy
import json
import math
import os
from pathlib import Path
import tempfile
from typing import Iterable

import cv2
import numpy as np


FORMAT_VERSION = 1
# 颜色编号与线上一致（红1/黄2/蓝3/绿4/黑5/浅蓝6）。BGR 只用于界面画框和文字。
COLOR_SPECS = {
    1: ("red", (0, 0, 255)),
    2: ("yellow", (0, 255, 255)),
    3: ("blue", (255, 0, 0)),
    4: ("green", (0, 255, 0)),
    5: ("black", (80, 80, 80)),
    6: ("light_blue", (255, 255, 0)),
}

# 未取样颜色的中性滑条初值：全量程、无任何颜色断言语义，
# 与作者现场预设（已删除）无关；该状态下 fitted=False，检测端拒绝使用。
NEUTRAL_BOUNDS = (0, 179, 0, 255, 0, 255)


class ColorCalibrationError(ValueError):
    """HSV 配置或取样数据不满足标定/检测要求。"""


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ColorCalibrationError(message)


def bounds_to_ranges(bounds: Iterable[int]) -> list[dict]:
    """把六个滑条值转换成一个或两个可供 ``inRange`` 使用的区间。

    Hue 是长度 180 的圆环。当 H_LOW 大于 H_HIGH 时，范围跨越红色的
    179→0 边界，因此拆成 ``0..H_HIGH`` 与 ``H_LOW..179`` 两段。
    （移植自源 ``bounds_to_ranges``，逻辑逐行保持。）
    """

    values = tuple(int(value) for value in bounds)
    _require(len(values) == 6, "HSV滑条值必须正好包含6个整数")
    h_low, h_high, s_low, s_high, v_low, v_high = values
    _require(0 <= h_low <= 179 and 0 <= h_high <= 179, "Hue必须位于0~179")
    _require(0 <= s_low <= s_high <= 255, "S上下限无效")
    _require(0 <= v_low <= v_high <= 255, "V上下限无效")
    if h_low <= h_high:
        return [{
            "lower": [h_low, s_low, v_low],
            "upper": [h_high, s_high, v_high],
        }]
    return [
        {
            "lower": [0, s_low, v_low],
            "upper": [h_high, s_high, v_high],
        },
        {
            "lower": [h_low, s_low, v_low],
            "upper": [179, s_high, v_high],
        },
    ]


def ranges_to_bounds(ranges: list[dict]) -> tuple[int, ...]:
    """把配置区间恢复为滑条值，并严格拒绝无法表达的组合。

    （移植自源 ``ranges_to_bounds``，逻辑逐行保持。）
    """

    _require(isinstance(ranges, list) and 1 <= len(ranges) <= 2,
             "每种颜色必须包含1或2个HSV区间")

    def triplet(hsv_range: dict, key: str) -> tuple[int, int, int]:
        try:
            values = tuple(int(value) for value in hsv_range[key])
        except (KeyError, TypeError, ValueError) as error:
            raise ColorCalibrationError("HSV区间字段格式无效") from error
        _require(len(values) == 3, "HSV上下限必须正好包含3个整数")
        return values

    if len(ranges) == 1:
        lower = triplet(ranges[0], "lower")
        upper = triplet(ranges[0], "upper")
        return (lower[0], upper[0], lower[1], upper[1], lower[2], upper[2])

    low_hue_part, high_hue_part = ranges
    first_lower = triplet(low_hue_part, "lower")
    first_upper = triplet(low_hue_part, "upper")
    second_lower = triplet(high_hue_part, "lower")
    second_upper = triplet(high_hue_part, "upper")
    _require(first_lower[0] == 0 and second_upper[0] == 179,
             "双HSV区间必须表示跨越Hue边界的范围")
    _require(second_lower[0] > first_upper[0],
             "双HSV区间必须在Hue边界两侧且不能互相重叠")
    _require(first_lower[1:] == second_lower[1:]
             and first_upper[1:] == second_upper[1:],
             "跨Hue边界的两个区间必须使用相同S/V范围")
    return (
        second_lower[0], first_upper[0],
        first_lower[1], first_upper[1],
        first_lower[2], first_upper[2],
    )


def _normalise_rect(value, name: str, width=None, height=None) -> dict:
    """校验一个 {x,y,width,height} 整数矩形（roi 用）。"""

    try:
        rectangle = {
            "x": int(value["x"]),
            "y": int(value["y"]),
            "width": int(value["width"]),
            "height": int(value["height"]),
        }
    except (KeyError, TypeError, ValueError) as error:
        raise ColorCalibrationError(f"{name}矩形格式无效") from error
    _require(rectangle["width"] > 0 and rectangle["height"] > 0,
             f"{name}宽高必须大于0")
    _require(rectangle["x"] >= 0 and rectangle["y"] >= 0,
             f"{name}不能超出图像左上边界")
    if width is not None and height is not None:
        _require(
            rectangle["x"] + rectangle["width"] <= width
            and rectangle["y"] + rectangle["height"] <= height,
            f"{name}超出{width}x{height}处理尺寸边界",
        )
    return rectangle


def validate_hsv_profile(document: dict, *, require_fitted: bool = False) -> dict:
    """严格校验 material_hsv.json 配置，返回原字典供调用方继续使用。

    ``require_fitted=True`` 供检测端使用：六色阈值必须全部来自取样
    标定（hsv_bounds_fitted=true），否则明确拒绝而不是静默检测。
    """

    try:
        _require(isinstance(document, dict), "HSV配置根节点必须是对象")
        _require(int(document["format_version"]) == FORMAT_VERSION,
                 "不支持的HSV配置版本")
        _require(document["color_space"] == "OpenCV_HSV",
                 "颜色空间必须为OpenCV_HSV")
        fitted_flag = document["hsv_bounds_fitted"]
        _require(isinstance(fitted_flag, bool),
                 "hsv_bounds_fitted必须为布尔值")

        processing = document["processing"]
        _require(isinstance(processing, dict), "processing必须是对象")
        width = processing["width"]
        height = processing["height"]
        _require(width is None or (isinstance(width, int)
                                   and not isinstance(width, bool)
                                   and width > 0),
                 "processing.width必须为null或正整数")
        _require(height is None or (isinstance(height, int)
                                    and not isinstance(height, bool)
                                    and height > 0),
                 "processing.height必须为null或正整数")
        _require((width is None) == (height is None),
                 "processing宽高必须同时记录或同时留空")
        rectification = processing["rectification"]
        _require(
            rectification is None
            or (isinstance(rectification, dict)
                and bool(str(rectification.get("calibration_file", "")).strip())),
            "rectification必须为null或包含calibration_file的矫正设置",
        )

        colors = document["colors"]
        _require(isinstance(colors, list) and len(colors) == 6,
                 "HSV配置必须正好包含6种颜色")
        ids = {int(item["color_id"]) for item in colors}
        _require(ids == set(COLOR_SPECS), "六色编号不完整或重复")
        for item in colors:
            color_id = int(item["color_id"])
            expected_name = COLOR_SPECS[color_id][0]
            _require(item["name"] == expected_name,
                     f"颜色{color_id}名称必须为{expected_name}")
            display_bgr = item["display_bgr"]
            _require(len(display_bgr) == 3 and all(
                0 <= int(value) <= 255 for value in display_bgr
            ), f"{expected_name}显示颜色无效")
            _require(isinstance(item["fitted"], bool),
                     f"{expected_name} fitted必须为布尔值")
            ranges = item["ranges"]
            if ranges is None:
                _require(item["fitted"] is False,
                         f"{expected_name}没有阈值却标记fitted")
            else:
                # ranges_to_bounds 同时验证双区间是否是合法的Hue环绕。
                bounds = ranges_to_bounds(ranges)
                bounds_to_ranges(bounds)
                for hsv_range in ranges:
                    lower = tuple(int(value) for value in hsv_range["lower"])
                    upper = tuple(int(value) for value in hsv_range["upper"])
                    _require(len(lower) == 3 and len(upper) == 3,
                             f"{expected_name} HSV区间长度无效")
                    limits = (179, 255, 255)
                    _require(all(
                        0 <= lower[index] <= upper[index] <= limits[index]
                        for index in range(3)
                    ), f"{expected_name} HSV区间越界")
        if fitted_flag:
            _require(
                all(item["fitted"] is True for item in colors)
                and all(item["ranges"] is not None for item in colors),
                "hsv_bounds_fitted=true要求六色全部完成取样标定",
            )

        # 弱光补偿只放宽黄/绿的亮度下界，不能改色相/饱和度或侵入已标定黑色域。
        low_light = document.get("low_light", {})
        _require(isinstance(low_light, dict), "low_light必须是对象")
        value_scale = low_light.get("value_scale", 1.0)
        _require(type(value_scale) in (int, float) and math.isfinite(value_scale)
                 and 0.5 <= value_scale <= 1.0,
                 "low_light.value_scale必须是0.5～1的有限数，1为关闭")
        if value_scale < 1.0:
            black = next(item for item in colors if int(item["color_id"]) == 5)
            _require(black["fitted"] is True and black["ranges"] is not None,
                     "弱光补偿需要已标定黑色范围")

        roi = document["roi"]
        if roi is not None:
            _normalise_rect(roi, "roi", width, height)

        detection = document["detection"]
        _require(isinstance(detection, dict), "detection必须是对象")
        scale = float(detection["processing_scale"])
        _require(0.25 <= scale <= 1.0, "processing_scale必须在0.25～1.0")
        for key in ("open_kernel_px", "close_kernel_px"):
            value = int(detection[key])
            _require(value >= 1 and value % 2 == 1,
                     f"{key}必须是正奇数")
        minimum_area = float(detection["minimum_area_px"])
        maximum_area = float(detection["maximum_area_px"])
        _require(0.0 < minimum_area < maximum_area, "物料面积范围无效")
        minimum_dimension = float(detection["minimum_dimension_px"])
        maximum_dimension = float(detection["maximum_dimension_px"])
        _require(0.0 < minimum_dimension < maximum_dimension,
                 "物料尺寸范围无效")
        _require(float(detection["maximum_aspect_ratio"]) >= 1.0,
                 "maximum_aspect_ratio不能小于1")
        _require(0.0 < float(detection["minimum_solidity"]) <= 1.0,
                 "minimum_solidity必须在0～1")
        _require(0.0 < float(detection["minimum_extent"]) <= 1.0,
                 "minimum_extent必须在0～1")
    except (IndexError, KeyError, TypeError, ValueError) as error:
        if isinstance(error, ColorCalibrationError):
            raise
        raise ColorCalibrationError("HSV配置字段格式无效") from error
    if require_fitted and not fitted_flag:
        raise ColorCalibrationError(
            "HSV阈值未完成六色取样标定(hsv_bounds_fitted=false)，拒绝用于检测"
        )
    return document


def load_hsv_profile(path: Path | str) -> dict:
    """读取并校验一份 material_hsv.json 配置。"""

    resolved = Path(path).expanduser().resolve()
    try:
        document = json.loads(resolved.read_text(encoding="utf-8"))
    except OSError as error:
        raise ColorCalibrationError(f"无法读取HSV配置：{resolved}: {error}") from error
    except json.JSONDecodeError as error:
        raise ColorCalibrationError(f"HSV配置不是有效JSON：{resolved}") from error
    return validate_hsv_profile(document)


def save_hsv_profile(path: Path | str, document: dict) -> None:
    """在目标目录中原子保存配置，避免程序中断留下半个文件。"""

    validate_hsv_profile(document)
    resolved = Path(path).expanduser().resolve()
    _require(resolved.parent.is_dir(), f"配置目录不存在：{resolved.parent}")
    temporary_name = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            dir=resolved.parent,
            prefix=f".{resolved.name}.",
            suffix=".tmp",
            delete=False,
        ) as temporary:
            temporary_name = temporary.name
            json.dump(document, temporary, ensure_ascii=False, indent=2)
            temporary.write("\n")
            temporary.flush()
            os.fsync(temporary.fileno())
        # NamedTemporaryFile 默认权限通常是0600。配置需要供同机其他
        # 视觉进程读取，因此在替换前统一设置为普通源码配置权限。
        os.chmod(temporary_name, 0o644)
        os.replace(temporary_name, resolved)
    except OSError as error:
        if temporary_name is not None:
            try:
                Path(temporary_name).unlink(missing_ok=True)
            except OSError:
                pass
        raise ColorCalibrationError(f"无法保存HSV配置：{resolved}: {error}") from error


def validate_camera_pixel_domain(profile, size, *, rectified_camera_matrix=None):
    """共享几何消费者必须使用当前处理图幅及同一内参域；只核验，不改实测值。"""
    _require((profile.image_width, profile.image_height) == tuple(size),
             "相机几何 profile 图幅与物料处理尺寸不一致")
    if rectified_camera_matrix is None:
        return  # 原始像素域由 camera_pixel_ray 应用一次登记畸变。
    _require(all(getattr(profile, name) == 0.0 for name in
                 ("dist_k1", "dist_k2", "dist_p1", "dist_p2", "dist_k3")),
             "已矫正图像的几何 profile 畸变必须为0，禁止二次去畸变")
    expected = np.array([[profile.fx, 0.0, profile.cx],
                         [0.0, profile.fy, profile.cy], [0.0, 0.0, 1.0]])
    actual = np.asarray(rectified_camera_matrix)
    _require(actual.shape == (3, 3) and np.all(np.isfinite(actual)) and
             np.allclose(actual, expected, rtol=1e-9, atol=1e-6),
             "几何 profile 内参与实际矫正 new_camera_matrix 不一致")


def read_rectification_maps(
    rectification: dict, size: tuple[int, int], base_dir: Path | str | None = None,
    *, camera_profile=None,
):
    """按配置的矫正设置读取相机内参并生成 remap 映射（标定/生产共享）。

    从 color_detection._read_rectification_maps 提升（移植自源实现，
    FileStorage 读取与 initUndistortRectifyMap/CV_16SC2 逐行保持；
    INTER_LINEAR 由调用方的 cv2.remap 使用，不另选校正算法）。
    calibration_file 相对 HSV 配置所在目录解析（base_dir；
    绝对路径原样使用）；缺文件/缺矩阵/分辨率不匹配在打开任何设备前
    明确报错。本函数只读文件，无相机/窗口/线程副作用；映射应在
    启动时只加载一次，不逐帧重建。
    """

    raw_path = Path(str(rectification["calibration_file"])).expanduser()
    if not raw_path.is_absolute() and base_dir is not None:
        path = (Path(base_dir) / raw_path).resolve()
    else:
        path = raw_path.resolve()
    if not path.is_file():
        raise ColorCalibrationError(f"矫正标定文件不存在：{path}")
    storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    if not storage.isOpened():
        raise ColorCalibrationError(f"无法读取矫正标定文件：{path}")
    try:
        width = int(storage.getNode("image_width").real())
        height = int(storage.getNode("image_height").real())
        camera_matrix = storage.getNode("camera_matrix").mat()
        distortion = storage.getNode("distortion_coefficients").mat()
        new_camera_matrix = storage.getNode("new_camera_matrix").mat()
    finally:
        storage.release()
    if (width, height) != tuple(size):
        raise ColorCalibrationError(
            f"矫正标定分辨率{width}x{height}与处理尺寸{size[0]}x{size[1]}不一致"
        )
    if any(item is None or not item.size for item in (
        camera_matrix, distortion, new_camera_matrix
    )):
        raise ColorCalibrationError("矫正标定文件缺少相机矩阵")
    if camera_profile is not None:
        validate_camera_pixel_domain(camera_profile, size, rectified_camera_matrix=new_camera_matrix)
    return cv2.initUndistortRectifyMap(
        camera_matrix,
        distortion,
        None,
        new_camera_matrix,
        tuple(size),
        cv2.CV_16SC2,
    )


def build_unfitted_profile() -> dict:
    """构造一份"待现场标定"的空配置。

    六色阈值、ROI、处理尺寸、矫正设置全部留空且 hsv_bounds_fitted=false；
    detection 段是移植源码的结构默认参数（作者相机/1280x720 口径），
    未经我方相机实测，只作为标定时的初始搜索范围。
    """

    document = {
        "format_version": FORMAT_VERSION,
        "color_space": "OpenCV_HSV",
        "hsv_bounds_fitted": False,
        "processing": {
            "width": None,
            "height": None,
            "rectification": None,
        },
        "colors": [
            {
                "color_id": color_id,
                "name": name,
                "display_bgr": list(display_bgr),
                "ranges": None,
                "fitted": False,
            }
            for color_id, (name, display_bgr) in sorted(COLOR_SPECS.items())
        ],
        "roi": None,
        "detection": {
            "processing_scale": 0.5,
            "open_kernel_px": 5,
            "close_kernel_px": 11,
            "minimum_area_px": 450.0,
            "maximum_area_px": 26000.0,
            "minimum_dimension_px": 18.0,
            "maximum_dimension_px": 210.0,
            "maximum_aspect_ratio": 2.35,
            "minimum_solidity": 0.55,
            "minimum_extent": 0.28,
        },
        "provenance": {
            "source_repository": "https://gitee.com/linsen06/cyqm_vision_gongxun",
            "source_commit": "ccb55c4939b75e0f658300c9201f09ef86e4e00d",
            "source_files": {
                "code/颜色标定.py":
                    "57eb2daa5b150f66b40e92058c32874635039def9594bed0dc0d8045c8d6fada",
                "code/material_pickup_detector.py":
                    "f1fc235dc80d54bb8e50bbf8976aebfad750fcec6a4fbfb15a5ae23571209867",
            },
            "license": (
                "upstream license not declared; ported with attribution, "
                "not our original work"
            ),
            "detection_params_note": (
                "detection段为移植源码的结构默认参数(作者1280x720口径)，"
                "未经我方相机实测；HSV阈值/ROI/处理尺寸留空待现场标定，"
                "保存阈值不等于现场验证通过(实际错色/误检由V4对照验证)。"
            ),
        },
    }
    return validate_hsv_profile(document)


def _find_color(document: dict, color: int | str) -> dict:
    if isinstance(color, str):
        matches = [item for item in document["colors"] if item["name"] == color]
    else:
        matches = [
            item for item in document["colors"]
            if int(item["color_id"]) == int(color)
        ]
    if len(matches) != 1:
        raise ColorCalibrationError(f"未知颜色：{color}")
    return matches[0]


def mask_from_hsv(hsv: np.ndarray, ranges: list[dict]) -> np.ndarray:
    """在已转换的 HSV 图上按一个或两个区间生成蒙版。

    （移植自源 ``_mask_from_hsv``；更名公开以便标定预览复用同一次
    BGR→HSV 的转换结果。）
    """

    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for hsv_range in ranges:
        lower = np.asarray(hsv_range["lower"], dtype=np.uint8)
        upper = np.asarray(hsv_range["upper"], dtype=np.uint8)
        mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lower, upper))
    return mask


def make_color_mask(
    frame: np.ndarray, color: int | str, config: dict
) -> np.ndarray:
    """使用公共配置从 BGR 图像生成指定颜色的单通道蒙版。"""

    validate_hsv_profile(config)
    _require(frame is not None and frame.ndim == 3 and frame.shape[2] == 3,
             "颜色识别要求BGR三通道图像")
    item = _find_color(config, color)
    _require(item["ranges"] is not None,
             f"{item['name']}阈值尚未标定，无法生成蒙版")
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    return _color_mask(hsv, item, config)


def _color_mask(hsv: np.ndarray, item: dict, config: dict) -> np.ndarray:
    """单路颜色掩码：显式弱光档仅降低黄/绿V下界，不改图像或产生第二检测结果。"""
    ranges = item["ranges"]
    scale = config.get("low_light", {}).get("value_scale", 1.0)
    if scale < 1.0 and int(item["color_id"]) in (2, 4):
        black = next(color for color in config["colors"] if int(color["color_id"]) == 5)
        black_floor = max(int(r["upper"][2]) for r in black["ranges"]) + 1
        adjusted = []
        for original in ranges:
            lower = list(original["lower"])
            # 原标定若已重叠黑色域，保持原下界，不再向下扩大该重叠。
            lower[2] = min(lower[2], max(math.ceil(lower[2] * scale), black_floor, 1))
            adjusted.append(dict(lower=lower, upper=original["upper"]))
        ranges = adjusted
    return mask_from_hsv(hsv, ranges)


def make_all_color_masks(frame: np.ndarray, config: dict) -> dict[int, np.ndarray]:
    """只做一次 BGR→HSV 转换并生成全部六色蒙版（检测端入口）。

    后续实时识别需要同时处理六种物料时应优先调用此接口，避免连续
    六次调用 ``make_color_mask`` 重复转换整张画面。配置必须已完成
    六色取样标定（require_fitted），否则明确拒绝。
    """

    validate_hsv_profile(config, require_fitted=True)
    _require(frame is not None and frame.ndim == 3 and frame.shape[2] == 3,
             "颜色识别要求BGR三通道图像")
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    return {
        int(item["color_id"]): _color_mask(hsv, item, config)
        for item in config["colors"]
    }


def make_color_masks_from_hsv(hsv: np.ndarray, config: dict) -> dict[int, np.ndarray]:
    """在已转换的 HSV 图上为"已有阈值"的颜色生成掩码（标定预览入口）。

    未取样的颜色（ranges=null）被跳过，因此调用方必须只做一次
    BGR→HSV 再传入本函数；这与 make_all_color_masks 的"一次转换、
    六色掩码"口径一致，同时允许半标定状态下预览已标定的颜色。
    """

    validate_hsv_profile(config)
    _require(hsv is not None and hsv.ndim == 3 and hsv.shape[2] == 3,
             "预览掩码要求HSV三通道图像")
    return {
        int(item["color_id"]): _color_mask(hsv, item, config)
        for item in config["colors"]
        if item["ranges"] is not None
    }


def estimate_hsv_bounds(
    sample_arrays: Iterable[np.ndarray], color_id: int
) -> tuple[int, ...]:
    """根据同色多个 ROI 的 HSV 像素稳健估计六个滑条值。

    （移植自源 ``estimate_hsv_bounds``，多ROI拼接、Hue圆形均值展开、
    2/98分位数与黑色全Hue特例逐行保持。）
    """

    arrays = [np.asarray(item, dtype=np.float64).reshape(-1, 3)
              for item in sample_arrays if np.asarray(item).size]
    _require(bool(arrays), "没有可用于统计的HSV样本")
    values = np.concatenate(arrays, axis=0)
    _require(len(values) >= 100, "有效HSV样本至少需要100个像素")

    saturation = values[:, 1]
    value = values[:, 2]
    if int(color_id) == 5:
        # 黑色的Hue不稳定且没有分类意义，使用全Hue并重点约束亮度。
        s_high = min(255, int(math.ceil(np.percentile(saturation, 98))) + 20)
        v_high = min(255, int(math.ceil(np.percentile(value, 98))) + 20)
        return (0, 179, 0, s_high, 0, v_high)

    hue = values[:, 0]
    angles = hue * (2.0 * math.pi / 180.0)
    mean_angle = math.atan2(np.mean(np.sin(angles)), np.mean(np.cos(angles)))
    center_hue = (mean_angle * 180.0 / (2.0 * math.pi)) % 180.0
    # 把Hue展开到圆形均值附近，再做普通百分位，红色不会被错误扩成全环。
    delta = ((hue - center_hue + 90.0) % 180.0) - 90.0
    h_low_unwrapped = math.floor(np.percentile(delta, 2)) + center_hue - 3
    h_high_unwrapped = math.ceil(np.percentile(delta, 98)) + center_hue + 3
    if h_high_unwrapped - h_low_unwrapped >= 179.0:
        h_low, h_high = 0, 179
    else:
        h_low = int(math.floor(h_low_unwrapped)) % 180
        h_high = int(math.ceil(h_high_unwrapped)) % 180

    s_low = max(0, int(math.floor(np.percentile(saturation, 2))) - 15)
    s_high = min(255, int(math.ceil(np.percentile(saturation, 98))) + 15)
    v_low = max(0, int(math.floor(np.percentile(value, 2))) - 20)
    v_high = min(255, int(math.ceil(np.percentile(value, 98))) + 20)
    return (h_low, h_high, s_low, s_high, v_low, v_high)


class HSVCalibrationSession:
    """不依赖窗口的多颜色取样、撤销、重置和阈值状态。

    （移植自源 ``HSVCalibrationSession``。改动：颜色阈值可以处于
    "未取样"状态（ranges=null、fitted=False、滑条显示中性全量程），
    取样/撤销会同步维护 fitted 位与文档中的阈值。）
    """

    MAX_SAMPLES_PER_COLOR = 20
    MAX_PIXELS_PER_SAMPLE = 50000

    def __init__(self, document: dict):
        self.document = deepcopy(validate_hsv_profile(document))
        self.samples = {color_id: [] for color_id in COLOR_SPECS}
        self.baseline_bounds = {color_id: None for color_id in COLOR_SPECS}
        self.dirty = False
        self.runtime_bounds: dict[int, tuple[int, ...]] = {}
        self.fitted: dict[int, bool] = {}
        for item in self.document["colors"]:
            color_id = int(item["color_id"])
            if item["ranges"] is None:
                self.runtime_bounds[color_id] = NEUTRAL_BOUNDS
                self.fitted[color_id] = False
            else:
                self.runtime_bounds[color_id] = ranges_to_bounds(item["ranges"])
                self.fitted[color_id] = bool(item["fitted"])

    def _item(self, color_id: int) -> dict:
        return _find_color(self.document, int(color_id))

    def bounds(self, color_id: int) -> tuple[int, ...]:
        return tuple(self.runtime_bounds[int(color_id)])

    def is_fitted(self, color_id: int) -> bool:
        return bool(self.fitted[int(color_id)])

    def all_fitted(self) -> bool:
        return all(bool(value) for value in self.fitted.values())

    def sample_count(self, color_id: int) -> int:
        return len(self.samples[int(color_id)])

    def set_bounds(self, color_id: int, bounds: Iterable[int]) -> None:
        ranges = bounds_to_ranges(bounds)
        color_id = int(color_id)
        if ranges != self._item(color_id)["ranges"]:
            self._item(color_id)["ranges"] = ranges
            self.runtime_bounds[color_id] = tuple(
                int(value) for value in bounds
            )
            self.dirty = True

    def _recalculate(self, color_id: int) -> None:
        self.set_bounds(
            color_id,
            estimate_hsv_bounds(self.samples[color_id], color_id),
        )
        self.fitted[color_id] = True
        self._item(color_id)["fitted"] = True

    def _revert_to_unfitted(self, color_id: int) -> None:
        item = self._item(color_id)
        item["ranges"] = None
        item["fitted"] = False
        self.runtime_bounds[color_id] = NEUTRAL_BOUNDS
        self.fitted[color_id] = False
        self.dirty = True

    def add_sample(self, color_id: int, hsv_pixels: np.ndarray) -> None:
        color_id = int(color_id)
        _require(len(self.samples[color_id]) < self.MAX_SAMPLES_PER_COLOR,
                 f"每种颜色最多{self.MAX_SAMPLES_PER_COLOR}个样本")
        pixels = np.asarray(hsv_pixels, dtype=np.uint8).reshape(-1, 3)
        _require(len(pixels) >= 100, "框选区域太小，有效像素不足100")
        if len(pixels) > self.MAX_PIXELS_PER_SAMPLE:
            step = int(math.ceil(len(pixels) / self.MAX_PIXELS_PER_SAMPLE))
            pixels = pixels[::step]
        if not self.samples[color_id]:
            # baseline=None 表示首次取样前该色处于未标定状态（滑条显示
            # 中性界但文档ranges为null）；已标定颜色则记录其原阈值。
            self.baseline_bounds[color_id] = (
                self.bounds(color_id) if self.is_fitted(color_id) else None
            )
        self.samples[color_id].append(pixels)
        self._recalculate(color_id)

    def undo_sample(self, color_id: int) -> bool:
        color_id = int(color_id)
        if not self.samples[color_id]:
            return False
        self.samples[color_id].pop()
        if self.samples[color_id]:
            self._recalculate(color_id)
        else:
            baseline = self.baseline_bounds[color_id]
            if baseline is not None:
                self.set_bounds(color_id, baseline)
            else:
                # 首个取样前处于未标定状态：撤销后回到 ranges=null。
                self._revert_to_unfitted(color_id)
            self.baseline_bounds[color_id] = None
        return True

    def clear_samples(self, color_id: int) -> None:
        color_id = int(color_id)
        if self.samples[color_id]:
            baseline = self.baseline_bounds[color_id]
            self.samples[color_id].clear()
            if baseline is not None:
                self.set_bounds(color_id, baseline)
            else:
                self._revert_to_unfitted(color_id)
        self.baseline_bounds[color_id] = None

    def reset_to_neutral(self, color_id: int) -> None:
        """把该色恢复为未取样中性状态（替代源实现的作者预设重置）。"""

        color_id = int(color_id)
        self.samples[color_id].clear()
        self.baseline_bounds[color_id] = None
        self.fitted[color_id] = False
        self._item(color_id)["fitted"] = False
        self._item(color_id)["ranges"] = None
        self.runtime_bounds[color_id] = NEUTRAL_BOUNDS
        self.dirty = True

    def mark_saved(self) -> None:
        self.dirty = False
