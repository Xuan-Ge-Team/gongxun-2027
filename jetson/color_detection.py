#!/usr/bin/env python3
"""六色 HSV 交互标定工具（唯一的交互标定入口）。

移植出处（许可未声明；保留作者与来源，不作为我方原创）：
- 来源仓库: https://gitee.com/linsen06/cyqm_vision_gongxun
- 固定提交: ccb55c4939b75e0f658300c9201f09ef86e4e00d
- 源文件:   code/颜色标定.py
  sha256 = 57eb2daa5b150f66b40e92058c32874635039def9594bed0dc0d8045c8d6fada
- 本文件复用对方的框选取样、实时预览、滑条微调、撤销/清空、保存逻辑
  （ColorCalibratorWindow 的鼠标/滑条/渲染交互与 run/main 主循环）。

相对源文件/旧版本文件的具体改动：
1. 消除旧 color_detection.py「导入即开相机」问题：本模块导入零副作用，
   cv2.VideoCapture/namedWindow 只在 main() 入口显式打开。
2. 配置统一走 --hsv-profile（默认 config/material_hsv.json）；
   保存后的文件由主程序 field_brain.py 加载。
3. 删除作者相机内参默认路径与作者现场预设；矫正设置只在配置
   processing.rectification 里显式给出时启用，否则如实提示"未矫正"。
4. 界面布局按当前相机实际分辨率自适应（不再写死 1280x720）；滑条纵向
   位置按高度比例换算，720p 下与源布局逐像素一致。
5. 预览从"仅当前色掩码"改为六色掩码同屏叠加：每色用自身显示色标注，
   被两种以上颜色同时命中的像素以白色显示，并在面板给出重叠像素数
   （多色阈值/掩码重叠在预览可见，供取色时修正）。
6. 颜色编号为我方六色：1:RED(红1) 2:YELLOW(黄2) 3:BLUE(蓝3)
   4:GREEN(绿4) 5:BLACK(黑5) 6:LT_BLUE(浅蓝6)。
7. R 键从"恢复作者预设"改为"恢复未取样中性全量程"（作者现场阈值不得
   当我方默认值）；保存只表示阈值已取样拟合，不表示现场验证通过。
8. Shift＋左键拖框设置检测工作ROI：保存进同一profile的
   roi={x,y,width,height}，坐标属矫正后的实际处理图像；普通左键拖框
   仍是当前颜色取样，最后一个取色框不会被当成工作范围。保存草稿
   允许缺项，但状态栏列出缺少的六色/工作ROI/处理尺寸；处理尺寸
   改变后越界的工作ROI被清除并要求重选，不静默缩放、不填全图。
   只有六色齐备且工作ROI齐备的配置能创建实际检测器
   （HsvMaterialDetector 的既有门，本工具不放宽）。

操作方式与源一致：按 1~6 选色，在物料内部按住左键拖出采样区域
（可累积多个 ROI），Shift＋左键拖框设置检测工作ROI，
U 撤销 / C 清空 / R 中性重置 / S 保存 / Q 退出。
本文件不属于整车运行路径。
"""

from __future__ import annotations

from datetime import datetime, timezone
import argparse
from pathlib import Path

import cv2
import numpy as np

from hsv_calibration import (
    COLOR_SPECS,
    ColorCalibrationError,
    HSVCalibrationSession,
    build_unfitted_profile,
    load_hsv_profile,
    make_color_masks_from_hsv,
    mask_from_hsv,
    read_rectification_maps,
    save_hsv_profile,
)


SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_PROFILE_PATH = SCRIPT_DIR / "config" / "material_hsv.json"
WINDOW_NAME = "HSV Color Calibrator"
SLIDER_NAMES = (
    "H_LOW",
    "H_HIGH",
    "S_LOW",
    "S_HIGH",
    "V_LOW",
    "V_HIGH",
)
SLIDER_MAXIMA = (179, 179, 255, 255, 255, 255)
PANEL_WIDTH = 360
# 720p 下与源工具的固定滑条位置 (150,220,290,360,430,500) 逐像素一致。
SLIDER_Y_FRACTIONS = (0.208, 0.306, 0.403, 0.500, 0.597, 0.694)
CAMERA_WARMUP_READS = 10


def slider_layout(frame_width: int, frame_height: int) -> dict:
    """按当前帧分辨率推导画布/滑条几何（界面适配现有分辨率）。"""

    canvas_width = int(frame_width) + PANEL_WIDTH
    return {
        "frame_width": int(frame_width),
        "frame_height": int(frame_height),
        "canvas_width": canvas_width,
        "slider_x_min": int(frame_width) + 30,
        "slider_x_max": canvas_width - 30,
        "slider_y_positions": tuple(
            max(60, int(round(fraction * int(frame_height))))
            for fraction in SLIDER_Y_FRACTIONS
        ),
    }


class ColorCalibratorWindow:
    """把标定会话连接到 OpenCV 窗口、鼠标和滑条（交互逻辑移植自源）。

    本类本身不打开相机也不创建窗口；create_window()/相机循环只在
    main() 里调用，因此导入与本类构造均无副作用（可离线测试）。
    """

    def __init__(self, session: HSVCalibrationSession, profile_path: Path):
        self.session = session
        self.profile_path = Path(profile_path).expanduser().resolve()
        self.selected_color_id = 1
        self.current_frame = None
        self.frozen_frame = None
        self.drag_start = None
        self.drag_current = None
        self.roi_drag_start = None
        self.roi_drag_current = None
        # 检测工作ROI（Shift+拖框设置），与取色框是不同用途；
        # 已有配置的 roi 在处理域不变时保留（见 set_frame_size）。
        self.work_roi = (
            dict(session.document["roi"])
            if session.document["roi"] is not None
            else None
        )
        self.active_slider_index = None
        self.sample_rectangles = {color_id: [] for color_id in COLOR_SPECS}
        self.status_message = "Select color 1-6, then drag inside material"
        self.frame_size = None
        self._layout = None
        self.slider_values = self.session.bounds(self.selected_color_id)

    def set_frame_size(self, frame_size: tuple[int, int]) -> None:
        if tuple(frame_size) != self.frame_size:
            self.frame_size = tuple(frame_size)
            self._layout = slider_layout(*self.frame_size)
            self._drop_work_roi_if_oversized()

    def _drop_work_roi_if_oversized(self) -> None:
        """处理域尺寸改变后，越界工作ROI不作静默缩放，清除并要求重选。"""

        if self.work_roi is None:
            return
        roi = self.work_roi
        if (roi["x"] + roi["width"] > self.frame_size[0]
                or roi["y"] + roi["height"] > self.frame_size[1]):
            self.work_roi = None
            self.status_message = (
                "处理尺寸已改变，原工作ROI越界已清除，"
                "请重新用Shift+拖框选择工作ROI"
            )

    def _require_layout(self) -> dict:
        if self._layout is None:
            raise ColorCalibrationError(
                "尚未获得画面帧，界面布局未知（先 set_frame_size）"
            )
        return self._layout

    def create_window(self) -> None:
        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(WINDOW_NAME, self._on_mouse)

    def _sync_trackbars(self) -> None:
        self.slider_values = self.session.bounds(self.selected_color_id)

    def _read_trackbars(self) -> tuple[int, ...]:
        return tuple(int(value) for value in self.slider_values)

    def _trackbars_valid(self, values: tuple[int, ...]) -> bool:
        return values[2] <= values[3] and values[4] <= values[5]

    def update_manual_thresholds(self) -> bool:
        values = self._read_trackbars()
        self.slider_values = values
        if not self._trackbars_valid(values):
            self.status_message = "INVALID: S_LOW<=S_HIGH and V_LOW<=V_HIGH"
            return False
        self.session.set_bounds(self.selected_color_id, values)
        return True

    def _clamp_point(self, x: int, y: int) -> tuple[int, int]:
        layout = self._require_layout()
        return (
            max(0, min(layout["frame_width"] - 1, int(x))),
            max(0, min(layout["frame_height"] - 1, int(y))),
        )

    def _slider_index_at(self, x: int, y: int):
        """返回鼠标命中的右侧滑条编号，未命中时返回 ``None``。"""

        layout = self._require_layout()
        if not layout["slider_x_min"] - 12 <= x <= layout["slider_x_max"] + 12:
            return None
        for index, slider_y in enumerate(layout["slider_y_positions"]):
            if abs(int(y) - slider_y) <= 22:
                return index
        return None

    def _set_slider_from_x(self, slider_index: int, x: int) -> None:
        """把右栏中的水平坐标映射成对应 H/S/V 整数值。"""

        layout = self._require_layout()
        x = max(layout["slider_x_min"], min(layout["slider_x_max"], int(x)))
        ratio = (
            (x - layout["slider_x_min"])
            / (layout["slider_x_max"] - layout["slider_x_min"])
        )
        maximum = SLIDER_MAXIMA[slider_index]
        values = list(self.slider_values)
        values[slider_index] = int(round(ratio * maximum))
        self.slider_values = tuple(values)
        if self.update_manual_thresholds():
            self.status_message = (
                f"{SLIDER_NAMES[slider_index]}={values[slider_index]}"
            )

    @staticmethod
    def _norm_rect(p1, p2):
        """把两组拖框点归一为 (x1, y1, x2, y2)。"""
        if p1 is None or p2 is None:
            return None
        return min(p1[0], p2[0]), min(p1[1], p2[1]), max(p1[0], p2[0]), max(p1[1], p2[1])

    def _normalised_rectangle(self):
        return self._norm_rect(self.drag_start, self.drag_current)

    def _normalised_roi_rectangle(self):
        return self._norm_rect(self.roi_drag_start, self.roi_drag_current)

    def _on_mouse(self, event, x, y, _flags, _userdata) -> None:
        if event == cv2.EVENT_LBUTTONDOWN:
            slider_index = self._slider_index_at(x, y)
            if slider_index is not None:
                self.active_slider_index = slider_index
                self._set_slider_from_x(slider_index, x)
                return
        if self.active_slider_index is not None:
            if event in (cv2.EVENT_MOUSEMOVE, cv2.EVENT_LBUTTONUP):
                self._set_slider_from_x(self.active_slider_index, x)
            if event == cv2.EVENT_LBUTTONUP:
                self.active_slider_index = None
            return

        # 右侧控制栏除滑条以外的区域不参与图像框选（取样与工作ROI都不进入）。
        layout = self._require_layout()
        if (
            x >= layout["frame_width"]
            and self.drag_start is None
            and self.roi_drag_start is None
        ):
            return
        point = self._clamp_point(x, y)
        # Shift＋左键拖框=设置检测工作ROI；普通左键拖框=当前颜色取样。
        shift_held = bool(int(_flags) & cv2.EVENT_FLAG_SHIFTKEY)
        if event == cv2.EVENT_LBUTTONDOWN:
            if self.current_frame is None:
                return
            if shift_held:
                self.roi_drag_start = point
                self.roi_drag_current = point
            else:
                self.frozen_frame = self.current_frame.copy()
                self.drag_start = point
                self.drag_current = point
        elif event == cv2.EVENT_MOUSEMOVE:
            if self.roi_drag_start is not None:
                self.roi_drag_current = point
            elif self.drag_start is not None:
                self.drag_current = point
        elif event == cv2.EVENT_LBUTTONUP:
            if self.roi_drag_start is not None:
                self._finish_work_roi_drag(point)
            elif self.drag_start is not None:
                self._finish_sample_drag(point)

    def _finish_work_roi_drag(self, point) -> None:
        self.roi_drag_current = point
        rectangle = self._normalised_roi_rectangle()
        self.roi_drag_start = None
        self.roi_drag_current = None
        try:
            self._accept_work_roi(rectangle)
        except ColorCalibrationError as error:
            self.status_message = f"Work ROI rejected: {error}"

    def _finish_sample_drag(self, point) -> None:
        self.drag_current = point
        rectangle = self._normalised_rectangle()
        try:
            self._accept_rectangle(rectangle)
        except ColorCalibrationError as error:
            self.status_message = f"Sample rejected: {error}"
        finally:
            self.drag_start = None
            self.drag_current = None
            self.frozen_frame = None

    def _accept_work_roi(self, rectangle) -> None:
        """接受一个 (x1,y1,x2,y2) 矩形作为检测工作ROI（处理后图像坐标）。"""

        x1, y1, x2, y2 = rectangle
        if x2 - x1 < 10 or y2 - y1 < 10:
            raise ColorCalibrationError("工作ROI宽高必须至少10px")
        if self.frame_size is None:
            raise ColorCalibrationError("尚无画面帧，无法记录工作ROI")
        if x2 > self.frame_size[0] or y2 > self.frame_size[1]:
            raise ColorCalibrationError(
                f"工作ROI超出{self.frame_size[0]}x{self.frame_size[1]}处理图像边界"
            )
        self.work_roi = {
            "x": int(x1),
            "y": int(y1),
            "width": int(x2 - x1),
            "height": int(y2 - y1),
        }
        self.session.dirty = True
        self.status_message = (
            f"Work ROI set: {self.work_roi['width']}x{self.work_roi['height']}"
            f" at ({self.work_roi['x']},{self.work_roi['y']})"
        )

    def missing_requirements(self) -> list:
        """列出距"可创建实际检测器"还缺的项（六色/工作ROI/处理尺寸）。"""

        missing = []
        unfitted = [
            color_id for color_id in sorted(COLOR_SPECS)
            if not self.session.is_fitted(color_id)
        ]
        if unfitted:
            missing.append(
                "colors " + ",".join(str(color_id) for color_id in unfitted)
            )
        if self.work_roi is None:
            missing.append("work-ROI")
        processing = self.session.document["processing"]
        if self.frame_size is None and (
            processing["width"] is None or processing["height"] is None
        ):
            missing.append("processing-size")
        return missing

    def _accept_rectangle(self, rectangle) -> None:
        x1, y1, x2, y2 = rectangle
        if x2 - x1 < 10 or y2 - y1 < 10:
            raise ColorCalibrationError("ROI width and height must be at least 10px")
        roi = self.frozen_frame[y1:y2, x1:x2]
        hsv_pixels = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV).reshape(-1, 3)
        self.session.add_sample(self.selected_color_id, hsv_pixels)
        self.sample_rectangles[self.selected_color_id].append(rectangle)
        self._sync_trackbars()
        count = self.session.sample_count(self.selected_color_id)
        self.status_message = f"Sample accepted: {count}/20"

    def select_color(self, color_id: int) -> None:
        self.selected_color_id = int(color_id)
        self._sync_trackbars()
        name = COLOR_SPECS[self.selected_color_id][0]
        self.status_message = f"Selected {self.selected_color_id} {name}"

    def undo(self) -> None:
        if self.session.undo_sample(self.selected_color_id):
            if self.sample_rectangles[self.selected_color_id]:
                self.sample_rectangles[self.selected_color_id].pop()
            self._sync_trackbars()
            self.status_message = "Last sample removed"
        else:
            self.status_message = "No sample to undo"

    def clear(self) -> None:
        self.session.clear_samples(self.selected_color_id)
        self.sample_rectangles[self.selected_color_id].clear()
        self._sync_trackbars()
        self.status_message = "Current color samples cleared"

    def reset(self) -> None:
        self.session.reset_to_neutral(self.selected_color_id)
        self.sample_rectangles[self.selected_color_id].clear()
        self._sync_trackbars()
        self.status_message = "Current color reset to unfitted neutral"

    def save(self) -> None:
        """保存当前配置（阈值+处理尺寸+工作ROI）。保存≠现场验证通过。

        草稿允许缺项（未取色/未选工作ROI）；无画面帧时不覆盖已记录的
        处理尺寸。保存后状态栏列出缺失项，完整配置才能创建检测器。
        """

        if not self.update_manual_thresholds():
            raise ColorCalibrationError("滑条上下限无效，配置尚未保存")
        document = self.session.document
        if self.frame_size is not None:
            document["processing"]["width"] = int(self.frame_size[0])
            document["processing"]["height"] = int(self.frame_size[1])
            # 工作ROI只来自Shift+拖框的显式选择，坐标属当前处理图像。
            document["roi"] = (
                dict(self.work_roi) if self.work_roi is not None else None
            )
        # fitted 表示阈值来自 ROI 取样估计，不代表实际检测验证通过。
        document["hsv_bounds_fitted"] = bool(self.session.all_fitted())
        document["saved_at_utc"] = datetime.now(timezone.utc).isoformat()
        for item in document["colors"]:
            color_id = int(item["color_id"])
            item["sample_count"] = self.session.sample_count(color_id)
        save_hsv_profile(self.profile_path, document)
        self.session.mark_saved()
        missing = self.missing_requirements()
        if missing:
            self.status_message = (
                f"Saved draft (missing: {'; '.join(missing)})"
            )
        else:
            self.status_message = f"Saved: {self.profile_path.name}"

    def _compose_overlay(self, frame: np.ndarray):
        """一次 BGR→HSV：六色掩码同屏上色，重叠像素白色显示。

        返回 (叠加图, 重叠掩码)；被 >=2 种颜色命中的像素即重叠。
        """

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        overlay = (frame.astype(np.float32) * 0.25).astype(np.uint8)
        overlap_count = np.zeros(frame.shape[:2], dtype=np.uint16)
        per_color_masks = {}
        for item in self.session.document["colors"]:
            if item["ranges"] is None:
                continue
            mask = mask_from_hsv(hsv, item["ranges"])
            color_id = int(item["color_id"])
            per_color_masks[color_id] = mask
            overlap_count += (mask > 0).astype(np.uint16)
        overlap_mask = overlap_count >= 2
        for color_id, mask in per_color_masks.items():
            overlay[mask > 0] = COLOR_SPECS[color_id][1]
        overlay[overlap_mask] = (255, 255, 255)
        return overlay, overlap_mask

    def render(self, frame: np.ndarray) -> np.ndarray:
        layout = self._require_layout()
        image_output, overlap_mask = self._compose_overlay(frame)
        overlap_px = int(overlap_mask.sum())
        color = COLOR_SPECS[self.selected_color_id][1]
        # 黑色本身适合做蒙版标签色，却不适合在黑色信息板上画文字和框。
        interface_color = (
            (220, 220, 220) if self.selected_color_id == 5 else color
        )
        for rectangle in self.sample_rectangles[self.selected_color_id]:
            x1, y1, x2, y2 = rectangle
            cv2.rectangle(
                image_output, (x1, y1), (x2, y2), interface_color, 2
            )
        # 工作ROI（Shift+拖框设置）：品红框+标签，与取色框明确区分。
        if self.work_roi is not None:
            roi_x = int(self.work_roi["x"])
            roi_y = int(self.work_roi["y"])
            roi_x2 = roi_x + int(self.work_roi["width"])
            roi_y2 = roi_y + int(self.work_roi["height"])
            cv2.rectangle(
                image_output, (roi_x, roi_y), (roi_x2, roi_y2),
                (255, 0, 255), 2,
            )
            cv2.putText(
                image_output, "WORK ROI",
                (roi_x, max(14, roi_y - 6)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 0, 255), 1,
                cv2.LINE_AA,
            )
        active_roi = self._normalised_roi_rectangle()
        if active_roi is not None:
            x1, y1, x2, y2 = active_roi
            cv2.rectangle(
                image_output, (x1, y1), (x2, y2), (255, 0, 255), 2
            )
        active_rectangle = self._normalised_rectangle()
        if active_rectangle is not None:
            x1, y1, x2, y2 = active_rectangle
            cv2.rectangle(
                image_output, (x1, y1), (x2, y2), (255, 255, 255), 2
            )

        name = COLOR_SPECS[self.selected_color_id][0].upper()
        h_low, h_high, s_low, s_high, v_low, v_high = self.slider_values
        hue_text = f"H={h_low}..{h_high}" + (
            " WRAP" if h_low > h_high else ""
        )
        state = "DIRTY" if self.session.dirty else "SAVED"
        fitted_text = (
            "ALL FITTED" if self.session.all_fitted() else "UNFITTED COLORS EXIST"
        )
        canvas = np.full(
            (layout["frame_height"], layout["canvas_width"], 3),
            (26, 26, 26), dtype=np.uint8,
        )
        canvas[:, :layout["frame_width"]] = image_output
        cv2.line(
            canvas,
            (layout["frame_width"], 0),
            (layout["frame_width"], layout["frame_height"] - 1),
            (90, 90, 90),
            2,
        )

        title_lines = [
            f"Color {self.selected_color_id}: {name}",
            (f"Samples={self.session.sample_count(self.selected_color_id)}/20  "
             f"State={state}"),
            self.status_message[:30],
        ]
        for index, text in enumerate(title_lines):
            cv2.putText(
                canvas,
                text,
                (layout["frame_width"] + 18, 30 + index * 31),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.58,
                (255, 255, 255) if index else interface_color,
                2,
                cv2.LINE_AA,
            )

        panel_x = layout["slider_x_min"]
        for index, (slider_name, value, maximum, slider_y) in enumerate(zip(
            SLIDER_NAMES,
            self.slider_values,
            SLIDER_MAXIMA,
            layout["slider_y_positions"],
        )):
            cv2.putText(
                canvas,
                f"{slider_name}: {value}",
                (panel_x, slider_y - 16),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.52,
                (220, 220, 220),
                1,
                cv2.LINE_AA,
            )
            cv2.rectangle(
                canvas,
                (panel_x, slider_y - 6),
                (layout["slider_x_max"], slider_y + 8),
                (70, 70, 70),
                -1,
            )
            knob_x = int(round(
                panel_x
                + value / maximum
                * (layout["slider_x_max"] - panel_x)
            ))
            cv2.rectangle(
                canvas,
                (panel_x, slider_y - 6),
                (knob_x, slider_y + 8),
                interface_color,
                -1,
            )
            cv2.circle(
                canvas, (knob_x, slider_y + 1), 9,
                (255, 255, 255), -1, cv2.LINE_AA,
            )

        fitted_flags = " ".join(
            f"{color_id}:{'F' if self.session.is_fitted(color_id) else '-'}"
            for color_id in sorted(COLOR_SPECS)
        )
        help_lines = [
            hue_text,
            f"S={s_low}..{s_high}  V={v_low}..{v_high}",
            f"FITTED {fitted_flags}  {fitted_text}",
            f"OVERLAP px={overlap_px} (white = multi-color)",
            "1-6: select color",
            "U: undo   C: clear   R: neutral",
            "S: save   Q/Esc: quit",
            "Drag: sample   Shift+Drag: work ROI",
        ]
        for index, text in enumerate(help_lines):
            cv2.putText(
                canvas,
                text,
                (layout["frame_width"] + 18, 555 + index * 27),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                (225, 225, 225),
                1,
                cv2.LINE_AA,
            )
        return canvas


def _read_rectification_maps(rectification: dict, size: tuple[int, int],
                             base_dir=None):
    """按配置里的矫正设置读取相机内参并生成 remap 映射（移植自源）。

    实现位于 hsv_calibration.read_rectification_maps（标定/生产共享，
    相对 calibration_file 按 HSV profile 所在目录解析）；此处保留兼容包装。
    """

    return read_rectification_maps(rectification, size, base_dir=base_dir)


def _open_camera(device, fps: float, expected_size):
    """打开唯一相机（只在 main 入口调用；移植自源并按配置尺寸校验）。"""

    camera = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not camera.isOpened():
        raise ColorCalibrationError(
            f"无法打开摄像头{device}，请确认主视觉程序没有占用它"
        )
    camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    if expected_size is not None:
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, int(expected_size[0]))
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, int(expected_size[1]))
    camera.set(cv2.CAP_PROP_FPS, float(fps))
    camera.set(cv2.CAP_PROP_BUFFERSIZE, 4)
    for _ in range(CAMERA_WARMUP_READS):
        ok, frame = camera.read()
        if ok and frame is not None:
            actual = (frame.shape[1], frame.shape[0])
            if expected_size is not None and actual != tuple(expected_size):
                camera.release()
                raise ColorCalibrationError(
                    f"摄像头实际分辨率为{actual[0]}x{actual[1]}，"
                    f"配置要求{expected_size[0]}x{expected_size[1]}"
                )
            return camera, actual
    camera.release()
    raise ColorCalibrationError(f"摄像头{device}已打开但无法读取画面")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="六色HSV框选与滑条标定工具（唯一交互标定入口）"
    )
    parser.add_argument(
        "--hsv-profile", type=Path, default=DEFAULT_PROFILE_PATH,
        help="HSV 配置路径（与 vision_main 使用的同一份 material_hsv.json）",
    )
    parser.add_argument(
        "--device", default="0",
        help="相机编号或设备节点（只在 main 入口打开）",
    )
    parser.add_argument("--fps", type=float, default=30.0)
    return parser.parse_args()


def _parse_device(device: str):
    text = str(device).strip()
    return int(text) if text.isdigit() else text


def run(args: argparse.Namespace) -> None:
    profile_path = Path(args.hsv_profile).expanduser().resolve()
    if profile_path.exists():
        document = load_hsv_profile(profile_path)
    else:
        document = build_unfitted_profile()
        print(f"配置不存在，使用未标定空配置：{profile_path}")
    session = HSVCalibrationSession(document)
    interface = ColorCalibratorWindow(session, profile_path)

    rectification = document["processing"]["rectification"]
    map1 = map2 = None
    if rectification is not None:
        # 处理尺寸必须先记录才能生成矫正映射。
        size = (document["processing"]["width"], document["processing"]["height"])
        if size[0] is None or size[1] is None:
            raise ColorCalibrationError(
                "配置了rectification但processing宽高未记录，无法矫正"
            )
        map1, map2 = _read_rectification_maps(
            rectification, size, base_dir=profile_path.parent
        )
    else:
        print("未配置矫正设置(processing.rectification=null)，使用原始帧")

    expected_size = (
        (document["processing"]["width"], document["processing"]["height"])
        if document["processing"]["width"] is not None else None
    )
    camera, actual_size = _open_camera(_parse_device(args.device), args.fps, expected_size)
    try:
        interface.set_frame_size(actual_size)
        interface.create_window()
        print("HSV calibrator controls:")
        print("  1-6 select color; drag left mouse inside material")
        print("  Shift+drag left mouse: set detection work ROI")
        print("  U undo; C clear; R neutral; S save; Q/Esc quit")
        while True:
            ok, raw = camera.read()
            if not ok or raw is None:
                raise ColorCalibrationError("标定过程中摄像头读取失败")
            corrected = (
                cv2.remap(raw, map1, map2, cv2.INTER_LINEAR)
                if map1 is not None else raw
            )
            actual = (corrected.shape[1], corrected.shape[0])
            if actual != interface.frame_size:
                interface.set_frame_size(actual)
            interface.current_frame = corrected
            interface.update_manual_thresholds()
            displayed_frame = (
                interface.frozen_frame
                if interface.frozen_frame is not None
                else corrected
            )
            cv2.imshow(WINDOW_NAME, interface.render(displayed_frame))
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), ord("Q"), 27):
                if session.dirty:
                    print("未保存的HSV修改已放弃")
                break
            if ord("1") <= key <= ord("6"):
                interface.select_color(key - ord("0"))
            elif key in (ord("u"), ord("U")):
                interface.undo()
            elif key in (ord("c"), ord("C")):
                interface.clear()
            elif key in (ord("r"), ord("R")):
                interface.reset()
            elif key in (ord("s"), ord("S")):
                try:
                    interface.save()
                    print(f"HSV配置已保存：{interface.profile_path}")
                except ColorCalibrationError as error:
                    interface.status_message = f"Save failed: {error}"
                    print(f"保存失败：{error}")
    finally:
        camera.release()
        cv2.destroyAllWindows()


def main() -> int:
    args = parse_args()
    try:
        run(args)
    except KeyboardInterrupt:
        print("\n已停止HSV标定工具")
        return 0
    except (ColorCalibrationError, cv2.error) as error:
        print(f"错误：{error}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
