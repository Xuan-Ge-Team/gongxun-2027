#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""field_brain.py — A_FIELD_LIGHT 极简无锁一体化上位机（视觉 + 避障 + 串口 + 可选网页地图）

设计原则（参考 XAUT 2025 极简稳定哲学，为比赛现场服务、方便修改）：
  1. 唯一串口拥有者，仅 4 条定长/短二进制帧（0xAA 0x55 + CRC16），零 ASCII 混跑、零 session/epoch/F6 锁；
  2. 直接复用现有标定好的 hsv_profile.json（HsvMaterialDetector）与圆环检测（ring_hough + ring_digit），零重标定；
  3. 直接内置 FieldGridPlanner（持久障碍记忆 + 补扫后自动锁图 + A* 避障），砍掉 UDP 进程中转；
  4. 触屏 UI（field_ui.py）仅通过 /tmp/field_ui_state.json 与 /tmp/field_start_cmd.json 通信，永不锁死；
  5. 可选 --web 参数按需在同一进程内起 8767 轻量网页地图（零重复 ROS2 节点，正式比赛可关掉省资源）。
"""
import argparse
import glob
import json
import math
import os
import struct
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

import field_lidar_planner as flp

# =============================================================================
# 1. 极简无锁 4 帧串口协议（与 MCU App/field_link.c 逐字节一致）
# =============================================================================
FL_SOF0 = 0xAA
FL_SOF1 = 0x55
FL_MAX_PAYLOAD = 64

FL_MSG_MCU_STATUS = 0x01      # MCU -> Jetson (44B)
FL_MSG_VISION_OBS = 0x02      # Jetson -> MCU (12B，兼作心跳)
FL_MSG_NAV_WAYPOINTS = 0x03   # Jetson -> MCU (4 + 4*N B)
FL_MSG_UI_START = 0x04        # Jetson -> MCU (1B: side=1北/2南)

FL_MCU_STATUS_LEN = 44
FL_VISION_OBS_LEN = 12
FL_MAX_WAYPOINTS = 8

NAV_FLAG_ACTIVE = 0x01
NAV_FLAG_MAP_LOCKED = 0x02

RUN_STATE_NAMES = {0: "WAIT", 1: "RUNNING", 2: "DONE", 3: "FAULT"}
VISION_MODE_NAMES = {0: "idle", 1: "mat", 2: "ring", 3: "turntable"}
MAT_CLASS_NAMES = ("红", "黄", "蓝", "绿", "黑", "浅蓝")
CLASS_BY_NAME = {"红": 1, "黄": 2, "蓝": 3, "绿": 4, "黑": 5, "浅蓝": 6,
                 "one": 1, "two": 2, "three": 3}

UI_STATE_FILE_DEFAULT = "/tmp/field_ui_state.json"
START_CMD_FILE_DEFAULT = "/tmp/field_start_cmd.json"
NAV_STATE_FILE_DEFAULT = "/tmp/field_nav_state.json"
CLEAR_FLAG_FILE_DEFAULT = "/tmp/field_nav_clear.flag"

# 视觉调试窗：主循环发布最新检测结果，/cam.mjpg 线程读取画框（dict 赋值原子，无锁）
CAM_DEBUG = {"res": None}


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
    return crc


def encode_frame(msg_type: int, payload: bytes) -> bytes:
    if len(payload) > FL_MAX_PAYLOAD:
        raise ValueError(f"payload too long: {len(payload)}")
    body = bytes([msg_type & 0xFF, len(payload) & 0xFF]) + payload
    crc = crc16_ccitt_false(body)
    return bytes([FL_SOF0, FL_SOF1]) + body + struct.pack("<H", crc)


def _ts() -> str:
    now_wall = time.time()
    ms = int((now_wall % 1.0) * 1000.0)
    return f"{time.strftime('%H:%M:%S', time.localtime(now_wall))}.{ms:03d}"


def decode_mcu_status(payload: bytes) -> Optional[dict]:
    if len(payload) not in (FL_MCU_STATUS_LEN, FL_MCU_STATUS_LEN + 2):
        return None
    (x_mm, y_mm, yaw_cdeg, goal_x_mm, goal_y_mm,
     req_id, nav_flags, run_state, step_idx,
     vision_mode, target_class, vision_profile,
     grasp_cnt, place_cnt, ready_for_start, raw_tc) = struct.unpack(
        "<iihiiBBBBBBBBBB16s", payload[:FL_MCU_STATUS_LEN]
    )
    place_fail_cnt = 0
    place_fail_last = 0
    if len(payload) >= FL_MCU_STATUS_LEN + 2:
        place_fail_cnt, place_fail_last = struct.unpack("<BB", payload[FL_MCU_STATUS_LEN:FL_MCU_STATUS_LEN + 2])
    tc = raw_tc.split(b"\x00", 1)[0].decode("ascii", errors="ignore").strip()
    return {
        "x_mm": int(x_mm),
        "y_mm": int(y_mm),
        "yaw_cdeg": int(yaw_cdeg),
        "goal_x_mm": int(goal_x_mm),
        "goal_y_mm": int(goal_y_mm),
        "req_id": int(req_id),
        "nav_active": int(nav_flags),
        "run_state": int(run_state),
        "step_idx": int(step_idx),
        "vision_mode": int(vision_mode),
        "target_class": int(target_class),
        "vision_profile": int(vision_profile),
        "grasp_cnt": int(grasp_cnt),
        "place_cnt": int(place_cnt),
        "place_fail_cnt": int(place_fail_cnt),
        "place_fail_last": int(place_fail_last),
        "ready_for_start": bool(ready_for_start),
        "task_code": tc,
    }


def encode_vision_obs(*, cam_ok: bool, found: bool, detected_class: int = 0,
                      align_stage: int = 0, dx_px: int = 0, dy_px: int = 0,
                      confidence: int = 0, frame_age_ms: int = 0,
                      ring_pitch_px: Optional[int] = None) -> bytes:
    dx = max(-32768, min(32767, int(round(dx_px))))
    dy = max(-32768, min(32767, int(round(dy_px))))
    conf = max(0, min(1000, int(confidence)))
    age = max(0, min(60000, int(frame_age_ms)))
    payload = struct.pack(
        "<BBBBhhHH",
        1 if cam_ok else 0,
        1 if found else 0,
        int(detected_class) & 0xFF,
        int(align_stage) & 0xFF,
        dx, dy, conf, age,
    )
    if ring_pitch_px is not None:
        payload += struct.pack("<H", max(0, min(65535, int(ring_pitch_px))))
    return encode_frame(FL_MSG_VISION_OBS, payload)


def encode_nav_waypoints(req_id: int, plan_seq: int, status: int,
                         waypoints: List[Tuple[int, int]],
                         obs_count: Optional[int] = None,
                         lidar_ok: Optional[bool] = None) -> bytes:
    pts = list(waypoints)[:FL_MAX_WAYPOINTS]
    buf = bytearray(struct.pack("<BBBB", req_id & 0xFF, plan_seq & 0xFF,
                                status & 0xFF, len(pts) & 0xFF))
    for wx, wy in pts:
        buf.extend(struct.pack("<hh", max(-32768, min(32767, int(round(wx)))),
                               max(-32768, min(32767, int(round(wy))))))
    if obs_count is not None:
        buf.extend(struct.pack("<HB", max(0, min(65535, int(obs_count))), 1 if lidar_ok else 0))
    return encode_frame(FL_MSG_NAV_WAYPOINTS, bytes(buf))


def encode_ui_start(side: int) -> bytes:
    return encode_frame(FL_MSG_UI_START, bytes([2 if int(side) == 2 else 1]))


class FieldFrameParser:
    """极简逐字节解析器：SOF0 -> SOF1 -> TYPE -> LEN -> PAYLOAD -> CRC16。"""

    def __init__(self):
        self._st = 0
        self._buf = bytearray()
        self._len = 0
        self._crc0 = 0
        self.ok_count = 0
        self.crc_err = 0

    def feed(self, data: bytes) -> List[Tuple[int, bytes]]:
        out: List[Tuple[int, bytes]] = []
        for b in data:
            if self._st == 0:
                if b == FL_SOF0:
                    self._st = 1
            elif self._st == 1:
                if b == FL_SOF1:
                    self._st = 2
                elif b != FL_SOF0:
                    self._st = 0
            elif self._st == 2:
                self._buf = bytearray([b])
                self._st = 3
            elif self._st == 3:
                if b > FL_MAX_PAYLOAD:
                    self._st = 0
                else:
                    self._buf.append(b)
                    self._len = b
                    self._st = 4 if b > 0 else 5
            elif self._st == 4:
                self._buf.append(b)
                if len(self._buf) >= 2 + self._len:
                    self._st = 5
            elif self._st == 5:
                self._crc0 = b
                self._st = 6
            elif self._st == 6:
                rx_crc = self._crc0 | (b << 8)
                calc = crc16_ccitt_false(bytes(self._buf))
                self._st = 0
                if rx_crc == calc:
                    self.ok_count += 1
                    out.append((self._buf[0], bytes(self._buf[2:])))
                else:
                    self.crc_err += 1
        return out


# =============================================================================
# 2. 串口自愈收发层（按 ch341 驱动自动寻找口，断线自动重连，永不崩）
# =============================================================================
def _tty_driver_name(dev: str) -> str:
    if os.name != "posix" or not dev:
        return ""
    name = os.path.basename(dev)
    drv_link = f"/sys/class/tty/{name}/device/driver"
    try:
        return os.path.basename(os.path.realpath(drv_link)).lower()
    except OSError:
        return ""


def find_ch341_port(preferred: Optional[str] = None) -> Optional[str]:
    if os.name != "posix":
        return preferred
    matches = []
    for dev in sorted(glob.glob("/dev/ttyUSB*")):
        if "ch341" in _tty_driver_name(dev):
            matches.append(dev)
    if preferred and preferred in matches:
        return preferred
    if matches:
        return matches[0]
    # 防呆：绝不误连 cp210x（思岚雷达口）；ch341 未加载时返回 None 持续等待，加载即自动连上
    if preferred and os.path.exists(preferred):
        drv = _tty_driver_name(preferred)
        if "cp210" not in drv:
            return preferred
    return None


class SerialLink:
    def __init__(self, port: Optional[str], baud: int = 115200):
        self.preferred = port or ""
        self.baud = int(baud)
        self.ser = None
        self.port_name = self.preferred
        self._last_open_t = 0.0
        self._last_wait_log_t = 0.0
        self.parser = FieldFrameParser()
        self.try_open(force=True)

    def try_open(self, force: bool = False) -> bool:
        if self.ser is not None:
            return True
        now = time.monotonic()
        if not force and (now - self._last_open_t) < 1.0:
            return False
        self._last_open_t = now
        target = find_ch341_port(self.preferred or None)
        if not target:
            if (now - self._last_wait_log_t) >= 5.0:
                self._last_wait_log_t = now
                print("[brain] 等待 ch341 (MCU 串口) 出现（拒绝误连 cp210x 雷达口）...", flush=True)
            return False
        try:
            import serial
            self.ser = serial.Serial(target, self.baud, timeout=0, write_timeout=0.3)
            self.port_name = target
            print(f"[brain] 串口已连接: {target} @{self.baud} 8N1", flush=True)
            return True
        except Exception as exc:
            print(f"[brain] 串口打开失败 ({target}): {exc}", flush=True)
            self.ser = None
            return False

    def close(self) -> None:
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def read_frames(self) -> List[Tuple[int, bytes]]:
        if self.ser is None:
            self.try_open()
            return []
        try:
            n = getattr(self.ser, "in_waiting", 0)
            chunk = self.ser.read(min(4096, max(n, 64))) if n > 0 else b""
        except Exception as exc:
            print(f"[brain] 串口读异常，准备重连: {exc}", flush=True)
            self.close()
            return []
        return self.parser.feed(chunk) if chunk else []

    def send(self, frame: bytes) -> bool:
        if self.ser is None:
            return False
        try:
            written = self.ser.write(frame)
            if written != len(frame):
                raise IOError(f"short write {written}/{len(frame)}")
            return True
        except Exception as exc:
            print(f"[brain] 串口写异常，准备重连: {exc}", flush=True)
            self.close()
            return False


# =============================================================================
# 3. 轻量化相机采集 + 复用现有 HSV / 圆环检测器（零重标定）
# =============================================================================
def parse_camera_index(raw) -> int:
    s = str(raw).strip()
    if s.isdigit():
        return int(s)
    digits = "".join(ch for ch in os.path.basename(s) if ch.isdigit())
    return int(digits) if digits else 0


# 双相机自适应参数表（按 USB VID:PID 自动识别，插哪台用哪套，免手工改配置）：
# - 0c45:636b (HJ USB 2.0 / C100): 广角大视场、自然色温、低噪点，圆环半径/间距更小；
# - 0bda:5844 (备用相机 Realtek): 窄视场、略偏蓝、噪点略高、实测 720p@30 MJPG 与环距 420px。
CAMERA_PROFILES = {
    "0c45:636b": {
        "name": "primary_0c45",
        "ema_alpha": 0.45,
        "ring_min_r": 15,
        "ring_max_r": 55,
        "ring_min_dist": 80,
        "ring_param2": 0.80,
        "hsv_file": "hsv_profile_0c45.json",
    },
    "0bda:5844": {
        "name": "backup_0bda",
        "ema_alpha": 0.35,
        "ring_min_r": 25,
        "ring_max_r": 55,
        "ring_min_dist": 300,
        "ring_param2": 0.80,
        "hsv_file": "hsv_profile_0bda.json",
    },
    "default": {
        "name": "default",
        "ema_alpha": 0.40,
        "ring_min_r": 15,
        "ring_max_r": 55,
        "ring_min_dist": 80,
        "ring_param2": 0.80,
        "hsv_file": "",
    },
}


def detect_camera_usb_id(cam_index: int) -> str:
    """在 Linux sysfs 读取 /dev/videoN 对应 USB 相机的 vid:pid（如 0c45:636b）；失败返回空串。"""
    if os.name != "posix" or cam_index < 0:
        return ""
    dev_link = f"/sys/class/video4linux/video{int(cam_index)}/device"
    if not os.path.exists(dev_link):
        return ""
    cur = os.path.realpath(dev_link)
    for _ in range(5):
        vid_p = os.path.join(cur, "idVendor")
        pid_p = os.path.join(cur, "idProduct")
        if os.path.isfile(vid_p) and os.path.isfile(pid_p):
            try:
                vid = Path(vid_p).read_text(encoding="utf-8").strip().lower()
                pid = Path(pid_p).read_text(encoding="utf-8").strip().lower()
                if vid and pid:
                    return f"{vid}:{pid}"
            except OSError:
                return ""
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent
    return ""


def resolve_camera_profile(cam_index: int, forced: str = "auto") -> dict:
    """按强制选项或 USB VID:PID 返回对应相机参数字典。"""
    key = (forced or "auto").strip().lower()
    usb_id = detect_camera_usb_id(cam_index) if key == "auto" else ""
    if key in ("0c45", "0c45:636b", "primary", "c100"):
        sel = "0c45:636b"
    elif key in ("0bda", "0bda:5844", "backup"):
        sel = "0bda:5844"
    elif usb_id in CAMERA_PROFILES:
        sel = usb_id
    elif usb_id.startswith("0c45:"):
        sel = "0c45:636b"
    elif usb_id.startswith("0bda:"):
        sel = "0bda:5844"
    else:
        sel = "default"
    prof = dict(CAMERA_PROFILES[sel])
    prof["usb_id"] = usb_id or (sel if sel != "default" else "unknown")
    return prof


class SimpleCamera:
    """独立采集线程：优先请求分辨率 MJPG@30fps（帧率不足自动降回 640x480 MJPG，避免落入 USB2 YUYV 坑）；掉线自动重开。"""

    def __init__(self, cam_index: int, width: int = 1280, height: int = 720,
                 profile_name: str = "default", min_hd_fps: float = 20.0):
        self.cam_index = int(cam_index)
        self.width = int(width)
        self.height = int(height)
        self.profile_name = str(profile_name or "default")
        self.min_hd_fps = float(min_hd_fps)
        self.actual_size = (self.width, self.height)
        self.actual_fps = 0.0
        self.actual_fmt = "MJPG"
        self._lock = threading.Lock()
        self._frame = None
        self._ts = 0.0
        self._stop = False
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()

    def _configure_cap(self, cap, w: int, h: int, use_mjpg: bool, min_fps: float = 0.0) -> bool:
        if use_mjpg:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        else:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(w))
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(h))
        cap.set(cv2.CAP_PROP_FPS, 30)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)  # 尽量关自动对焦防下探拉风箱失焦（驱动不支持会静默忽略）
        fps = float(cap.get(cv2.CAP_PROP_FPS) or 0.0)
        if min_fps > 0.0 and 0.0 < fps < min_fps:
            return False
        for _ in range(3):
            ok, img = cap.read()
            if ok and img is not None and img.size > 0:
                self.actual_size = (int(img.shape[1]), int(img.shape[0]))
                self.actual_fps = fps
                self.actual_fmt = "MJPG" if use_mjpg else "YUYV"
                with self._lock:
                    self._frame = img
                    self._ts = time.monotonic()
                return True
        return False

    def _try_open_index(self, idx: int, backend: int):
        cap = cv2.VideoCapture(idx, backend)
        if not cap.isOpened():
            cap.release()
            return None
        # 1) 优先请求分辨率 MJPG（高清时检查协商帧率≥min_hd_fps，防某些相机 720p 掉到 5~10fps）
        hd_req = (self.width, self.height) != (640, 480)
        if self._configure_cap(cap, self.width, self.height, use_mjpg=True,
                               min_fps=(self.min_hd_fps if hd_req else 0.0)):
            return cap
        # 2) 关键回退：永远先试 640x480 MJPG（0c45:636b 在 USB2 下 YUYV read() 会失败，MJPG 满 30fps）
        if hd_req and self._configure_cap(cap, 640, 480, use_mjpg=True, min_fps=0.0):
            return cap
        # 3) 最后兜底：640x480 YUYV
        if self._configure_cap(cap, 640, 480, use_mjpg=False, min_fps=0.0):
            return cap
        cap.release()
        return None

    def _open_cap(self):
        # Jetson OpenCV 默认 GStreamer 后端起流易败；显式 CAP_V4L2 出帧稳定。
        backend = cv2.CAP_V4L2 if os.name == "posix" else cv2.CAP_ANY
        candidates = [self.cam_index]
        if os.name == "posix":
            for dev in sorted(glob.glob("/dev/video*")):
                idx = parse_camera_index(dev)
                if idx not in candidates:
                    candidates.append(idx)
        for idx in candidates:
            cap = self._try_open_index(idx, backend)
            if cap is not None:
                self.cam_index = idx
                fps_s = f"@{self.actual_fps:.0f}fps" if self.actual_fps > 0 else ""
                print(f"[brain] 相机已打开: /dev/video{self.cam_index} "
                      f"{self.actual_size[0]}x{self.actual_size[1]}{fps_s} ({self.actual_fmt}) "
                      f"[profile={self.profile_name}]", flush=True)
                return cap
        return None

    def _loop(self):
        cap = None
        bad = 0
        while not self._stop:
            if cap is None:
                cap = self._open_cap()
                if cap is None:
                    time.sleep(0.5)
                    continue
                bad = 0
            ok, img = cap.read()
            if ok and img is not None:
                bad = 0
                now = time.monotonic()
                with self._lock:
                    self._frame = img
                    self._ts = now
            else:
                bad += 1
                if bad >= 15:
                    print("[brain] 相机无帧，自动重开...", flush=True)
                    cap.release()
                    cap = None
                time.sleep(0.03)
        if cap is not None:
            cap.release()

    def get_latest(self):
        with self._lock:
            return self._frame, self._ts

    def is_alive(self, max_stale_sec: float = 0.8) -> bool:
        with self._lock:
            return self._frame is not None and (time.monotonic() - self._ts) <= max_stale_sec

    def stop(self):
        self._stop = True


def _select_ring_strip(raw: list, expected_pitch_raw: float) -> list:
    """从霍夫候选中筛出共线等距水平环带（最多 3 环），剔除带外伪圆防止挤占前 3 槽或错号。"""
    if len(raw) <= 1:
        return list(raw)
    pts = sorted(raw, key=lambda r: r[0])
    n = len(pts)
    best_3 = None
    best_3_score = None
    for i in range(n):
        for j in range(i + 1, n):
            for k in range(j + 1, n):
                tri = (pts[i], pts[j], pts[k])
                ys = (tri[0][1], tri[1][1], tri[2][1])
                rs = (tri[0][2], tri[1][2], tri[2][2])
                mean_r = (rs[0] + rs[1] + rs[2]) / 3.0
                y_span = max(ys) - min(ys)
                r_span = max(rs) - min(rs)
                if y_span > max(36.0, 1.8 * mean_r) or r_span > max(8.0, 0.40 * mean_r):
                    continue
                g1 = tri[1][0] - tri[0][0]
                g2 = tri[2][0] - tri[1][0]
                if (g1 < 0.50 * expected_pitch_raw or g1 > 1.75 * expected_pitch_raw or
                        g2 < 0.50 * expected_pitch_raw or g2 > 1.75 * expected_pitch_raw):
                    continue
                if abs(g1 - g2) > max(28.0, 0.35 * max(g1, g2)):
                    continue
                score = y_span + r_span + 0.5 * abs(g1 - g2) - 0.05 * (tri[0][3] + tri[1][3] + tri[2][3])
                if best_3_score is None or score < best_3_score:
                    best_3_score = score
                    best_3 = [tri[0], tri[1], tri[2]]
    if best_3 is not None:
        return best_3

    best_2 = None
    best_2_score = None
    for i in range(n):
        for j in range(i + 1, n):
            a, b = pts[i], pts[j]
            mean_r = 0.5 * (a[2] + b[2])
            y_span = abs(a[1] - b[1])
            r_span = abs(a[2] - b[2])
            gap = b[0] - a[0]
            if y_span > max(36.0, 1.8 * mean_r) or r_span > max(8.0, 0.40 * mean_r):
                continue
            if gap < 0.50 * expected_pitch_raw or gap > 2.60 * expected_pitch_raw:
                continue
            score = y_span + r_span - 0.05 * (a[3] + b[3])
            if best_2_score is None or score < best_2_score:
                best_2_score = score
                best_2 = [a, b]
    if best_2 is not None:
        return best_2
    return [max(pts, key=lambda r: r[3])]


def _assign_ring_slots(order_pairs: list, ring1_side: str, scx: float, norm_x: float,
                       pitch_est: float, req_slot: int, ring_ref, profile: int) -> list:
    """结合数字 OCR、锚定参考与环距分布为 1~2 个带内候选分配真实环号 1..3。"""
    if len(order_pairs) == 2:
        (r0, dn0), (r1, dn1) = order_pairs
        gap = abs(r1[0] - r0[0]) * norm_x
        step = 2 if gap >= 1.55 * pitch_est else 1
        o0, o1 = CLASS_BY_NAME.get(dn0, 0), CLASS_BY_NAME.get(dn1, 0)
        if profile == 254 and ring_ref is not None:
            a_pair = sorted(ring_ref.anchor_slots)
            return [(r0[0], r0[1], r0[3], int(a_pair[0])),
                    (r1[0], r1[1], r1[3], int(a_pair[1]))]
        if o0 in (1, 2, 3) and o1 in (1, 2, 3) and (o1 - o0 == step or o0 < o1):
            return [(r0[0], r0[1], r0[3], o0), (r1[0], r1[1], r1[3], o1)]
        if o0 in (1, 2, 3) and 1 <= o0 + step <= 3:
            return [(r0[0], r0[1], r0[3], o0), (r1[0], r1[1], r1[3], o0 + step)]
        if o1 in (1, 2, 3) and 1 <= o1 - step <= 3:
            return [(r0[0], r0[1], r0[3], o1 - step), (r1[0], r1[1], r1[3], o1)]
        dir_sign = 1.0 if ring1_side == "left" else -1.0
        sdx0 = dir_sign * ((r0[0] - scx) * norm_x)
        sdx1 = dir_sign * ((r1[0] - scx) * norm_x)
        if req_slot in (1, 2, 3):
            cands = [(1, 3)] if step == 2 else [(1, 2), (2, 3)]
            best_pair = min(
                cands,
                key=lambda p: ((sdx0 - (p[0] - req_slot) * pitch_est) ** 2 +
                               (sdx1 - (p[1] - req_slot) * pitch_est) ** 2),
            )
            return [(r0[0], r0[1], r0[3], best_pair[0]),
                    (r1[0], r1[1], r1[3], best_pair[1])]
        return [(r0[0], r0[1], r0[3], 1), (r1[0], r1[1], r1[3], 1 + step if step == 1 else 3)]

    r, dn = order_pairs[0]
    ocr_id = CLASS_BY_NAME.get(dn, 0)
    if ocr_id in (1, 2, 3):
        return [(r[0], r[1], r[3], ocr_id)]
    dir_sign = 1.0 if ring1_side == "left" else -1.0
    half_pitch = pitch_est * 0.45
    sdx = dir_sign * ((r[0] - scx) * norm_x)
    if req_slot in (1, 2, 3):
        if abs(sdx) <= half_pitch:
            off = 0
        else:
            mag = max(1, int(round(abs(sdx) / pitch_est)))
            off = -mag if sdx < 0.0 else mag
        rid = max(1, min(3, req_slot + off))
    else:
        rid = 2
    return [(r[0], r[1], r[3], rid)]


class _MedianEMA:
    """3 帧中值 + EMA 混合滤波：1 帧尖峰/反光噪点当场剔除，同时保持亚像素平滑无拖尾。"""

    def __init__(self, alpha: float = 0.35, win: int = 3):
        self.alpha = float(alpha)
        self.win = max(1, int(win))
        self.vals: Dict[str, Tuple[float, float]] = {}
        self.hist: Dict[str, List[Tuple[float, float]]] = {}

    def reset(self):
        self.vals.clear()
        self.hist.clear()

    def update(self, key: str, x: float, y: float, jump_px: float = 65.0) -> Tuple[float, float]:
        fx, fy = float(x), float(y)
        prev = self.vals.get(key)
        if prev is None or abs(fx - prev[0]) > jump_px or abs(fy - prev[1]) > jump_px:
            self.hist[key] = [(fx, fy)]
            self.vals[key] = (fx, fy)
            return self.vals[key]
        h = self.hist.setdefault(key, [])
        h.append((fx, fy))
        if len(h) > self.win:
            del h[:-self.win]
        xs = sorted(p[0] for p in h)
        ys = sorted(p[1] for p in h)
        mx, my = xs[len(xs) // 2], ys[len(ys) // 2]
        a = self.alpha
        self.vals[key] = (a * mx + (1.0 - a) * prev[0], a * my + (1.0 - a) * prev[1])
        return self.vals[key]


class VisionRunner:
    """高清自适应视觉引擎（支持 1280x720 / 1920x1080 / 640x480 任意分辨率免重标定）：
    - 复用现有 hsv_profile.json 的 H/S/V 拟合阈值，自动按分辨率等比缩放 ROI/面积/形态学核，彻底去掉分辨率拒收门；
    - 宽于 640 的采集帧所有模式先降采样到 640 宽再处理，配合 3x3 高斯去噪与凸包融合亚像素质心（抗高光缺口）；
    - 圆环霍夫复用备用相机实测参数 (param2=0.80, r=25..55) 并按分辨率自适应缩放；
    - 输出 (dx, dy) 统一归一化到 MCU 规范 640x480 虚拟像素系，零改动 MCU 增益参数。"""

    CANON_W = 640.0
    CANON_H = 480.0

    def __init__(self, hsv_profile_path: Optional[str], ring1_side: str = "left",
                 cam_profile: Optional[dict] = None,
                 ring_min_r: Optional[int] = None, ring_max_r: Optional[int] = None,
                 ring_min_dist: Optional[int] = None, ring_param2: Optional[float] = None):
        prof = dict(CAMERA_PROFILES["default"])
        if cam_profile:
            prof.update(cam_profile)
        self.cam_profile = prof
        self.hsv_detector = None
        self.hsv_profile: Optional[dict] = None
        self._make_all_masks = None
        self._make_one_mask = None
        self.map1 = None
        self.map2 = None
        self.expected_size = None
        self.ring1_side = ring1_side
        self.ema = _MedianEMA(alpha=float(prof["ema_alpha"]), win=3)
        self.ring_min_r = int(prof["ring_min_r"] if ring_min_r is None else ring_min_r)
        self.ring_max_r = int(prof["ring_max_r"] if ring_max_r is None else ring_max_r)
        self.ring_min_dist = int(prof["ring_min_dist"] if ring_min_dist is None else ring_min_dist)
        self.ring_param2 = float(prof["ring_param2"] if ring_param2 is None else ring_param2)
        self._last_mode = -1
        self._last_cls = -1
        self._last_prof = -1
        self._ring_hough = None
        self._ring_digit = None
        self._ring_ref = None
        self._ring_ref_slot = 0
        self._anchor_frame_id = 0
        self._measured_pitch_px: Optional[float] = None
        self._pair_pitch_12: Optional[float] = None
        self._pair_pitch_23: Optional[float] = None
        self._pitch_outlier_cnt = 0
        self._pitch_outlier_cand = 0.0
        self._load_detectors(hsv_profile_path)

    def _load_detectors(self, profile_path: Optional[str]):
        try:
            import ring_hough
            import ring_digit
            self._ring_hough = ring_hough
            self._ring_digit = ring_digit
        except Exception as exc:
            print(f"[brain] 警告: 圆环检测模块导入失败: {exc}", flush=True)

        if not profile_path:
            base_dir = Path(__file__).resolve().parent
            cam_hsv = self.cam_profile.get("hsv_file") or ""
            if cam_hsv and (base_dir / cam_hsv).exists():
                profile_path = str(base_dir / cam_hsv)
            elif (base_dir / "hsv_profile.json").exists():
                profile_path = str(base_dir / "hsv_profile.json")
        if not profile_path or not os.path.exists(profile_path):
            print(f"[brain] 警告: 未找到 hsv_profile ({profile_path})，物料检测待配置", flush=True)
            return
        try:
            from hsv_calibration import (
                load_hsv_profile, read_rectification_maps,
                make_all_color_masks, make_color_mask,
            )
            from hsv_material_detector import HsvMaterialDetector
            doc = load_hsv_profile(profile_path)
            self.hsv_detector = HsvMaterialDetector(doc)
            self.hsv_profile = self.hsv_detector.profile
            self._make_all_masks = make_all_color_masks
            self._make_one_mask = make_color_mask
            proc = self.hsv_profile["processing"]
            self.expected_size = (int(proc["width"]), int(proc["height"]))
            rect = proc.get("rectification")
            if rect:
                self.map1, self.map2 = read_rectification_maps(
                    rect, self.expected_size,
                    base_dir=Path(profile_path).expanduser().resolve().parent,
                )
            print(f"[brain] 已加载 HSV 标定: {profile_path} (标定基准 {self.expected_size[0]}x{self.expected_size[1]}, "
                  f"支持高清自适应)", flush=True)
        except Exception as exc:
            print(f"[brain] 警告: HSV 标定加载失败 ({profile_path}): {exc}", flush=True)

    @staticmethod
    def _odd_k(val: float) -> int:
        k = max(1, int(round(val)))
        return k if (k % 2 == 1) else (k + 1)

    def _detect_hsv_hd(self, frame, target_class: int, full_frame: bool) -> List[Tuple[int, float, float, float, float]]:
        """原生分辨率全高清 HSV 物料检测（不降采样、不拒收高分辨率、凸包融合抗反光缺口）。"""
        prof = self.hsv_profile
        if prof is None or self._make_all_masks is None:
            return []
        h, w = frame.shape[:2]
        pw, ph = self.expected_size if self.expected_size else (640, 480)
        sx = float(w) / max(1.0, float(pw))
        sy = float(h) / max(1.0, float(ph))
        s_lin = math.sqrt(sx * sy)
        s_area = sx * sy

        if full_frame:
            x0, y0, rw, rh = 0, 0, w, h
        else:
            r = prof["roi"]
            x0 = max(0, min(w - 1, int(round(r["x"] * sx))))
            y0 = max(0, min(h - 1, int(round(r["y"] * sy))))
            rw = max(1, min(w - x0, int(round(r["width"] * sx))))
            rh = max(1, min(h - y0, int(round(r["height"] * sy))))

        crop = frame[y0:y0 + rh, x0:x0 + rw]
        # 轻度 3x3 高斯滤除 CMOS 彩噪，保留高清轮廓锐度
        smooth = cv2.GaussianBlur(crop, (3, 3), 0)
        if 1 <= target_class <= 6 and self._make_one_mask is not None:
            masks = {target_class: self._make_one_mask(smooth, target_class, prof)}
        else:
            masks = self._make_all_masks(smooth, prof)

        det = prof["detection"]
        k_open = self._odd_k(float(det["open_kernel_px"]) * min(sx, sy))
        k_close = self._odd_k(float(det["close_kernel_px"]) * min(sx, sy))
        open_ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_open, k_open))
        close_ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_close, k_close))

        min_area = float(det["minimum_area_px"]) * s_area
        max_area = float(det["maximum_area_px"]) * s_area
        min_dim = float(det["minimum_dimension_px"]) * s_lin
        max_dim = float(det["maximum_dimension_px"]) * s_lin
        max_ar = float(det["maximum_aspect_ratio"])
        min_sol = float(det["minimum_solidity"])
        min_ext = float(det["minimum_extent"])

        cands: List[Tuple[int, float, float, float, float]] = []
        for cid, raw_m in masks.items():
            m = cv2.morphologyEx(raw_m, cv2.MORPH_OPEN, open_ker)
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, close_ker)
            contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area = float(cv2.contourArea(cnt))
                if not (min_area <= area <= max_area):
                    continue
                _bx, _by, bw, bh = cv2.boundingRect(cnt)
                if min(bw, bh) < min_dim or max(bw, bh) > max_dim:
                    continue
                if (max(bw, bh) / max(1.0, float(min(bw, bh)))) > max_ar:
                    continue
                hull = cv2.convexHull(cnt)
                hull_area = float(cv2.contourArea(hull))
                if hull_area <= 0.0:
                    continue
                solidity = area / hull_area
                extent = area / max(1.0, float(bw * bh))
                if solidity < min_sol or extent < min_ext:
                    continue
                mom = cv2.moments(cnt)
                if abs(mom["m00"]) < 1e-6:
                    continue
                cx = float(mom["m10"] / mom["m00"]) + x0
                cy = float(mom["m01"] / mom["m00"]) + y0
                # 圆柱物料高光缺口补偿：若实心度偏低，融合凸包质心避免高光把中心拉偏
                if solidity < 0.90:
                    hm = cv2.moments(hull)
                    if abs(hm["m00"]) >= 1e-6:
                        hcx = float(hm["m10"] / hm["m00"]) + x0
                        hcy = float(hm["m01"] / hm["m00"]) + y0
                        cx = 0.65 * cx + 0.35 * hcx
                        cy = 0.65 * cy + 0.35 * hcy
                score = max(0.0, min(1.0, 0.55 * solidity + 0.45 * min(1.0, extent / 0.75)))
                cands.append((int(cid), cx, cy, area, score))
        return cands

    def process(self, frame, frame_ts: float, mode: int, target_class: int, profile: int = 0) -> dict:
        if mode != self._last_mode or target_class != self._last_cls or profile != self._last_prof:
            self.ema.reset()
            if mode == 0 or (profile == 253 and self._last_prof != 253) or (profile == 253 and target_class != self._ring_ref_slot):
                self._ring_ref = None
                self._ring_ref_slot = 0
            self._last_mode = mode
            self._last_cls = target_class
            self._last_prof = profile

        age_ms = max(0, int((time.monotonic() - frame_ts) * 1000.0))
        if mode == 0 or frame is None:
            return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": 0}

        h, w = frame.shape[:2]
        # 所有模式统一降采样到 640 宽：
        # 环检测预处理核、霍夫半径范围与数字模板均按 640 基准制作，降采样后回到设计尺度，
        # 同时减轻车上 CPU 负担。
        if w > 640:
            dw = 640
            dh = max(1, int(round(float(h) * dw / float(w))))
            frame = cv2.resize(frame, (dw, dh), interpolation=cv2.INTER_AREA)
            h, w = frame.shape[:2]
        # 归一化到 MCU 规范 640x480 虚拟像素系：按降采样后的尺寸换算，MCU 增益零改动
        scx, scy = w * 0.5, h * 0.5
        norm_x = self.CANON_W / max(1.0, float(w))
        norm_y = self.CANON_H / max(1.0, float(h))

        if mode in (1, 3):  # 1=mat(配置ROI；profile=2/12为放前复核全幅查邻环已放物料), 3=turntable(整帧)
            if self.hsv_profile is None:
                return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": 0}
            img = frame
            if self.map1 is not None and self.expected_size == (w, h):
                img = cv2.remap(frame, self.map1, self.map2, cv2.INTER_LINEAR)
            mat_col = (target_class & 0x0F) if (mode == 1 and profile in (2, 12)) else target_class
            delta_code = ((target_class >> 4) & 0x0F) if (mode == 1 and profile in (2, 12)) else 0
            cands = self._detect_hsv_hd(img, mat_col if mat_col > 0 else 0,
                                        full_frame=(mode == 3 or profile in (2, 12)))
            if not cands:
                return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": 0}
            if mat_col > 0:
                matched = [c for c in cands if c[0] == mat_col]
                if not matched:
                    return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": 0}
                if delta_code in (1, 2, 3, 4, 5):
                    offset_slots = delta_code - 3
                    pitch_est = (self._measured_pitch_px
                                 if self._measured_pitch_px
                                 else max(135.0, float(self.ring_min_dist) * 1.45))
                    if offset_slots != 0:
                        non_center = [c for c in matched
                                      if math.hypot((c[1] - scx) * norm_x, (c[2] - scy) * norm_y) >= 0.40 * pitch_est]
                        if not non_center:
                            return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": 0}
                        matched = non_center
                    sign_x = -1.0 if self.ring1_side == "right" else 1.0
                    exp_x = scx + (offset_slots * sign_x * pitch_est) / norm_x
                    best = min(matched, key=lambda c: (c[1] - exp_x) ** 2 + (c[2] - scy) ** 2)
                else:
                    best = max(matched, key=lambda c: c[3])
            elif mode == 3:
                tt_cands = [c for c in cands if c[0] in (1, 2, 4)] or cands
                best = min(tt_cands, key=lambda c: (c[1] - scx) ** 2 + (c[2] - scy) ** 2)
            else:
                best = max(cands, key=lambda c: c[3])
            cid, cx, cy, _area, score = best
            # 转换到规范 640x480 浮点坐标后再滤波（跨分辨率 jump_px 口径一致）
            dx_c = (cx - scx) * norm_x
            dy_c = (cy - scy) * norm_y
            fdx, fdy = self.ema.update(f"m{cid}", dx_c, dy_c, jump_px=65.0)
            return {
                "found": True, "cls": cid,
                "dx": int(round(fdx)), "dy": int(round(fdy)),
                "conf": int(round(max(0.0, min(1.0, score)) * 1000)),
                "age_ms": age_ms, "stage": 1,
            }

        if mode == 2 and self._ring_hough is not None:  # ring（含 253/254 精放、2/12 放前复核、11/250/251 放宽阈值重试）
            relaxed = profile in (11, 12, 250, 251)
            eff_prof = {11: 1, 12: 2, 251: 253, 250: 254}.get(profile, profile)
            stage_out = 253 if eff_prof == 253 else (254 if eff_prof == 254 else (2 if eff_prof == 2 else 0))
            if eff_prof == 254:
                req_slot = target_class & 0x0F
                held_color = (target_class >> 4) & 0x0F
                ref_ring = req_slot
            elif eff_prof == 2:
                req_slot = target_class & 0x0F
                ref_ring = (target_class >> 4) & 0x0F
                if ref_ring not in (1, 2, 3):
                    ref_ring = req_slot
                held_color = 0
            else:
                req_slot = target_class
                ref_ring = target_class
                held_color = 0

            pitch_out = int(round(self._measured_pitch_px)) if self._measured_pitch_px else 0
            if eff_prof == 2:
                pair = {ref_ring, req_slot}
                if pair == {1, 2} and self._pair_pitch_12 is not None:
                    pitch_out = int(round(self._pair_pitch_12))
                elif pair == {2, 3} and self._pair_pitch_23 is not None:
                    pitch_out = int(round(self._pair_pitch_23))
            if eff_prof == 253 and self._ring_ref is not None and self._ring_ref_slot == req_slot:
                return {"found": True, "cls": req_slot, "dx": 0, "dy": 0, "conf": 1000,
                        "age_ms": age_ms, "stage": 253, "pitch_px": pitch_out}

            scale_r = float(w) / self.CANON_W
            pitch_est = self._measured_pitch_px if self._measured_pitch_px else max(135.0, float(self.ring_min_dist) * 1.45)
            expected_pitch_raw = (self._measured_pitch_px if self._measured_pitch_px else max(135.0, float(self.ring_min_dist))) * scale_r
            p2 = max(0.68, float(self.ring_param2) - 0.12) if relaxed else float(self.ring_param2)
            raw = self._ring_hough.detect_rings(
                frame,
                min_radius=max(10, int(round(self.ring_min_r * scale_r))),
                max_radius=max(30, int(round(self.ring_max_r * scale_r))),
                min_dist=max(60, int(round(self.ring_min_dist * scale_r))),
                param2=p2,
                max_rings=6,
            )
            if eff_prof == 253 and (not relaxed) and len(raw) < 3:
                raw_retry = self._ring_hough.detect_rings(
                    frame,
                    min_radius=max(10, int(round(self.ring_min_r * scale_r))),
                    max_radius=max(30, int(round(self.ring_max_r * scale_r))),
                    min_dist=max(60, int(round(self.ring_min_dist * scale_r))),
                    param2=max(0.68, float(self.ring_param2) - 0.12),
                    max_rings=6,
                )
                if len(raw_retry) >= 3:
                    raw = raw_retry

            held_xy_raw = None
            held_xy_canon = None
            if eff_prof == 254:
                if (self._ring_ref is None or self._ring_ref_slot != req_slot
                        or req_slot not in (1, 2, 3) or held_color not in (1, 2, 3, 4, 5, 6)
                        or self.hsv_profile is None):
                    return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": 254, "pitch_px": pitch_out}
                img_mat = frame
                if self.map1 is not None and self.expected_size == (w, h):
                    img_mat = cv2.remap(frame, self.map1, self.map2, cv2.INTER_LINEAR)
                mcands = self._detect_hsv_hd(img_mat, held_color, full_frame=True)
                matched_m = [c for c in mcands if c[0] == held_color]
                if not matched_m:
                    return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": 254, "pitch_px": pitch_out}
                _cid, hcx, hcy, _harea, hscore = max(matched_m, key=lambda c: c[3])
                held_xy_raw = (hcx, hcy)
                held_xy_canon = (hcx * norm_x, hcy * norm_y)
                if len(raw) >= 3:
                    # 滤除霍夫误把持料圆面当成圆环的伪圆，保留两侧锚定空环
                    filtered_raw = [r for r in raw if math.hypot(r[0] - hcx, r[1] - hcy) > max(r[2] * 1.1, 35.0 * scale_r)]
                    if len(filtered_raw) >= 2:
                        raw = filtered_raw
            elif eff_prof == 2 and ref_ring != req_slot:
                # 放前复核：当前中心是 req_slot 下的持料，过滤掉中心附近的持料伪圆，只留邻环
                raw = [r for r in raw if abs((r[0] - scx) * norm_x) >= 0.40 * pitch_est]

            raw = _select_ring_strip(raw, expected_pitch_raw)
            if not raw:
                return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": stage_out, "pitch_px": pitch_out}
            named = []
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            dnames = []
            if self._ring_digit is not None:
                dnames = [self._ring_digit.digit_name(self._ring_digit.recognize_digit(gray, r[0], r[1], r[2])[0])
                          for r in raw]
            if len(raw) == 3 and all(dnames) and len(set(dnames)) == 3:
                named = [(r[0], r[1], r[3], CLASS_BY_NAME.get(dn, 0)) for r, dn in zip(raw, dnames)]
            elif len(raw) == 3:
                raw_s = sorted(raw, key=lambda r: r[0], reverse=(self.ring1_side == "right"))
                named = [(r[0], r[1], r[3], idx + 1) for idx, r in enumerate(raw_s)]
            else:
                # 视野只见 1~2 个带内环时，结合部分/完整 OCR、环距分布与 ring1_side 分配真实环号
                order_pairs = sorted(
                    list(zip(raw, dnames if dnames else [""] * len(raw))),
                    key=lambda item: item[0][0],
                    reverse=(self.ring1_side == "right"),
                )
                named = _assign_ring_slots(
                    order_pairs, self.ring1_side, scx, norm_x, pitch_est,
                    req_slot, self._ring_ref, eff_prof,
                )

            # 三环全检出时实时测量规范 640x480 环距像素（同步回传 MCU 算 150mm/px 增益）
            if len(named) == 3 and {n[3] for n in named} == {1, 2, 3}:
                by_id = {n[3]: (n[0] * norm_x, n[1] * norm_y) for n in named}
                p12 = math.hypot(by_id[2][0] - by_id[1][0], by_id[2][1] - by_id[1][1])
                p23 = math.hypot(by_id[3][0] - by_id[2][0], by_id[3][1] - by_id[2][1])
                p_cur = 0.5 * (p12 + p23)
                if 60.0 <= p_cur <= 500.0:
                    # 环距野点保护——突变 >15% 须连续 3 帧一致才采纳，防误检单帧拉偏增益
                    accepted = False
                    switched = False
                    if self._measured_pitch_px is None:
                        self._measured_pitch_px = p_cur
                        self._pitch_outlier_cnt = 0
                        accepted = True
                        switched = True
                    elif abs(p_cur - self._measured_pitch_px) > 0.15 * self._measured_pitch_px:
                        if self._pitch_outlier_cnt == 0 or abs(p_cur - self._pitch_outlier_cand) <= 0.15 * self._pitch_outlier_cand:
                            self._pitch_outlier_cand = p_cur if self._pitch_outlier_cnt == 0 else (0.5 * self._pitch_outlier_cand + 0.5 * p_cur)
                            self._pitch_outlier_cnt += 1
                        else:
                            self._pitch_outlier_cand = p_cur
                            self._pitch_outlier_cnt = 1
                        if self._pitch_outlier_cnt >= 3:
                            self._measured_pitch_px = self._pitch_outlier_cand
                            self._pitch_outlier_cnt = 0
                            accepted = True
                            switched = True
                    else:
                        self._pitch_outlier_cnt = 0
                        self._measured_pitch_px = 0.5 * self._measured_pitch_px + 0.5 * p_cur
                        accepted = True
                    if accepted:
                        if 60.0 <= p12 <= 500.0:
                            self._pair_pitch_12 = p12 if (switched or self._pair_pitch_12 is None) else (0.5 * self._pair_pitch_12 + 0.5 * p12)
                        if 60.0 <= p23 <= 500.0:
                            self._pair_pitch_23 = p23 if (switched or self._pair_pitch_23 is None) else (0.5 * self._pair_pitch_23 + 0.5 * p23)
                    pitch_out = int(round(self._measured_pitch_px))
                    if eff_prof == 2:
                        pair = {ref_ring, req_slot}
                        if pair == {1, 2} and self._pair_pitch_12 is not None:
                            pitch_out = int(round(self._pair_pitch_12))
                        elif pair == {2, 3} and self._pair_pitch_23 is not None:
                            pitch_out = int(round(self._pair_pitch_23))

            if eff_prof == 253:
                if req_slot not in (1, 2, 3) or len(named) != 3:
                    return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": 253, "pitch_px": pitch_out}
                by_slot = {}
                for cx_r, cy_r, _conf, rid in named:
                    cx_c, cy_c = cx_r * norm_x, cy_r * norm_y
                    if not (8.0 < cx_c < self.CANON_W - 8.0 and 8.0 < cy_c < self.CANON_H - 8.0) or rid not in (1, 2, 3):
                        return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": 253, "pitch_px": pitch_out}
                    by_slot[rid] = (cx_c, cy_c)
                if set(by_slot) != {1, 2, 3}:
                    return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": 253, "pitch_px": pitch_out}
                try:
                    from ring_anchor_geometry import reference_from_three
                    self._anchor_frame_id += 1
                    self._ring_ref = reference_from_three(
                        by_slot[1], by_slot[2], by_slot[3],
                        source_session=1, frame_id=self._anchor_frame_id, target_slot=req_slot,
                    )
                    self._ring_ref_slot = req_slot
                    return {"found": True, "cls": req_slot, "dx": 0, "dy": 0, "conf": 1000,
                            "age_ms": age_ms, "stage": 253, "pitch_px": pitch_out}
                except ValueError:
                    return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": 253, "pitch_px": pitch_out}

            if eff_prof == 254:
                by_slot = {}
                for cx_r, cy_r, _conf, rid in named:
                    cx_c, cy_c = cx_r * norm_x, cy_r * norm_y
                    if (8.0 < cx_c < self.CANON_W - 8.0 and 8.0 < cy_c < self.CANON_H - 8.0
                            and rid in (1, 2, 3) and rid not in by_slot):
                        by_slot[rid] = (cx_c, cy_c)
                a1, a2 = self._ring_ref.anchor_slots
                if a1 not in by_slot or a2 not in by_slot or held_xy_canon is None:
                    return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": 254, "pitch_px": pitch_out}
                try:
                    from ring_anchor_geometry import estimate_from_sides
                    self._anchor_frame_id += 1
                    est = estimate_from_sides(
                        self._ring_ref, by_slot[a1], by_slot[a2], held_xy_canon,
                        source_session=1, frame_id=self._anchor_frame_id,
                    )
                    fdx, fdy = self.ema.update(f"p{req_slot}_{held_color}", est.error_xy[0], est.error_xy[1], jump_px=80.0)
                    return {
                        "found": True, "cls": req_slot,
                        "dx": int(round(fdx)), "dy": int(round(fdy)),
                        "conf": int(round(max(0.0, min(1.0, float(hscore))) * 1000)),
                        "age_ms": age_ms, "stage": 254, "pitch_px": pitch_out,
                    }
                except ValueError:
                    return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": 254, "pitch_px": pitch_out}

            want_cls = ref_ring if eff_prof == 2 else target_class
            chosen = None
            if want_cls in (1, 2, 3):
                m = [n for n in named if n[3] == want_cls]
                if m:
                    chosen = min(m, key=lambda n: (n[0] - scx) ** 2 + (n[1] - scy) ** 2)
                elif eff_prof != 2 and named:
                    # 目标环暂被遮挡时保留真实邻环号(cls != target_class)，交 MCU 邻环推算/定位
                    chosen = min(named, key=lambda n: (n[0] - scx) ** 2 + (n[1] - scy) ** 2)
            else:
                chosen = min(named, key=lambda n: (n[0] - scx) ** 2 + (n[1] - scy) ** 2)
            if chosen is None:
                return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": stage_out, "pitch_px": pitch_out}
            cx, cy, conf, rid = chosen
            dx_c = (cx - scx) * norm_x
            dy_c = (cy - scy) * norm_y
            fdx, fdy = self.ema.update(f"r{rid}", dx_c, dy_c, jump_px=80.0)
            if eff_prof in (0, 1) and len(named) == 3 and {n[3] for n in named} == {1, 2, 3}:
                stage_out = 3  # 3环全检出高置信身份，MCU 放行大偏差直对
            return {
                "found": True, "cls": rid,
                "dx": int(round(fdx)), "dy": int(round(fdy)),
                "conf": int(round(max(0.0, min(1.0, float(conf))) * 1000)),
                "age_ms": age_ms, "stage": stage_out, "pitch_px": pitch_out,
            }

        return {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": age_ms, "stage": 0}


# =============================================================================
# 4. 系统内存监测 + 可选 8767 轻量网页地图（内置于同一进程，零额外 ROS2 节点）
# =============================================================================
def read_sys_health() -> dict:
    info = {"mem_used_mb": 0, "mem_total_mb": 0, "mem_pct": 0, "load1": 0.0}
    try:
        total_kb = avail_kb = 0
        with open("/proc/meminfo", "r", encoding="utf-8") as f:
            for line in f:
                if line.startswith("MemTotal:"):
                    total_kb = int(line.split()[1])
                elif line.startswith("MemAvailable:"):
                    avail_kb = int(line.split()[1])
                if total_kb and avail_kb:
                    break
        if total_kb > 0:
            used_kb = max(0, total_kb - avail_kb)
            info["mem_total_mb"] = total_kb // 1024
            info["mem_used_mb"] = used_kb // 1024
            info["mem_pct"] = int(round(100.0 * used_kb / total_kb))
    except OSError:
        pass
    try:
        with open("/proc/loadavg", "r", encoding="utf-8") as f:
            info["load1"] = round(float(f.read().split()[0]), 2)
    except (OSError, ValueError, IndexError):
        pass
    return info


def atomic_write_json(path: str, data: dict) -> None:
    if not path:
        return
    tmp = f"{path}.tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, separators=(",", ":"))
    os.replace(tmp, path)


def start_embedded_web(daemon: flp.FieldNavDaemon, port: int, clear_flag_file: str,
                       cam: "SimpleCamera | None" = None,
                       is_running_cb=None, web_host: str = "127.0.0.1") -> None:
    """复用 field_grid_viewer.py 的页面模板，在当前进程内起轻量 8767 网页（0 额外进程/0 重复 ROS2 节点）。
    cam 不为 None 时额外提供 /cam.mjpg 实时视觉调试流（浏览器直开，~4.5fps 轻载）。"""
    import field_grid_viewer as fgv
    cache = {"t": 0.0, "body": b"{}"}
    lock = threading.Lock()

    class _H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_POST(self):
            if self.path == "/api/clear_obs":
                if is_running_cb is not None and is_running_cb():
                    print(f"[{_ts()}] [brain] 运行中拒绝网页清障请求 /api/clear_obs", flush=True)
                    self.send_response(409)
                    self.send_header("Content-Type", "application/json")
                    self.end_headers()
                    self.wfile.write(b'{"ok":false,"error":"robot running"}')
                    return
                try:
                    with open(clear_flag_file, "w", encoding="utf-8") as f:
                        f.write(str(time.time()))
                except OSError:
                    pass
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(b'{"ok":true}')
            else:
                self.send_response(404)
                self.end_headers()

        def do_GET(self):
            if self.path == "/cam.mjpg":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                self.connection.settimeout(10)
                last = 0.0
                while True:
                    now = time.monotonic()
                    if now - last < 0.22:
                        time.sleep(0.02)
                        continue
                    last = now
                    frame = None
                    if cam is not None:
                        img, _ts = cam.get_latest()
                        if img is not None:
                            frame = cv2.resize(img, (480, 360))
                    if frame is None:
                        frame = np.zeros((360, 480, 3), dtype=np.uint8)
                    res = CAM_DEBUG.get("res")
                    if res and res.get("found"):
                        h, w = frame.shape[:2]
                        cx = int(w / 2 + res["dx"] * w / 640)
                        cy = int(h / 2 + res["dy"] * h / 480)
                        cv2.rectangle(frame, (cx - 28, cy - 28), (cx + 28, cy + 28), (0, 255, 0), 2)
                        cv2.putText(frame, "cls%d c%d" % (res["cls"], res["conf"]),
                                    (cx + 34, cy), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
                    cv2.circle(frame, (frame.shape[1] // 2, frame.shape[0] // 2), 3, (255, 128, 0), -1)
                    if cam is not None:
                        cv2.putText(frame, f"{cam.actual_size[0]}x{cam.actual_size[1]} {cam.profile_name}",
                                    (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (255, 220, 80), 2)
                    ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 68])
                    if not ok:
                        continue
                    jpg = buf.tobytes()
                    try:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ")
                        self.wfile.write(str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                        self.wfile.flush()
                    except Exception:
                        return
                return
            if self.path == "/api/grid":
                now = time.monotonic()
                with lock:
                    if (now - cache["t"]) >= 0.25 or not cache["body"]:
                        st = daemon.build_viewer_state(now=now, point_stride=2)
                        st["source"] = "brain"
                        st["isl"] = fgv.ISL
                        st["work"] = fgv.WORK
                        st["start"] = fgv.START
                        st["known"] = fgv.KNOWN
                        st["sys"] = read_sys_health()
                        cache["body"] = json.dumps(st, separators=(",", ":")).encode("utf-8")
                        cache["t"] = now
                    body = cache["body"]
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
            else:
                body = fgv.PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.end_headers()
                self.wfile.write(body)

    def _serve():
        srv = ThreadingHTTPServer((web_host, int(port)), _H)
        print(f"[brain] 轻量网页地图已开启: http://{web_host}:{port}", flush=True)
        srv.serve_forever()

    threading.Thread(target=_serve, daemon=True).start()


# =============================================================================
# 5. 主循环（串口 + 视觉 + 雷达避障 + 零锁 UI 文件桥）
# =============================================================================
def poll_start_cmd_file(path: str) -> Optional[int]:
    if not path or not os.path.exists(path):
        return None
    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        os.remove(path)
        side = int(data.get("side", 0))
        return side if side in (1, 2) else None
    except Exception:
        try:
            os.remove(path)
        except OSError:
            pass
        return None


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="A_FIELD_LIGHT 极简无锁一体化上位机")
    p.add_argument("--uart", default="", help="MCU 串口（留空自动按 ch341 识别）")
    p.add_argument("--camera", default="0", help="摄像头编号或 /dev/videoN（-1=禁用相机）")
    p.add_argument("--cam-profile", default="auto", choices=("auto", "0c45", "0bda", "primary", "backup"),
                   help="相机参数档（auto=按 USB VID:PID 自动识别 0c45:636b 原相机 / 0bda:5844 备用相机）")
    p.add_argument("--cam-width", type=int, default=1280, help="相机采集宽（默认 1280，不支持或帧率低自动降 640x480 MJPG）")
    p.add_argument("--cam-height", type=int, default=720, help="相机采集高（默认 720）")
    p.add_argument("--ring-min-r", type=int, default=None, help="圆环最小半径(640基准px，留空按相机档自动定)")
    p.add_argument("--ring-max-r", type=int, default=None, help="圆环最大半径(640基准px，留空按相机档自动定)")
    p.add_argument("--ring-min-dist", type=int, default=None, help="圆环最小间距(640基准px，留空按相机档自动定)")
    p.add_argument("--ring-param2", type=float, default=None, help="霍夫圆度阈值(留空按相机档自动定)")
    p.add_argument("--hsv-profile", default="", help="HSV 标定 JSON 路径（留空优先同目录 hsv_profile_<vid>.json，再回退 hsv_profile.json）")
    p.add_argument("--ring1-side", choices=("left", "right"), default="left")
    p.add_argument("--scan-topic", default="/scan", help="ROS2 雷达话题")
    p.add_argument("--robot-radius-mm", type=int, default=150)
    p.add_argument("--lidar-yaw-offset", type=float, default=90.0)
    p.add_argument("--lidar-offset-x", type=float, default=0.0, help="雷达相对车心前向(+X车头)安装偏移 mm")
    p.add_argument("--lidar-offset-y", type=float, default=0.0, help="雷达相对车心左侧(+Y车左)安装偏移 mm")
    p.add_argument("--confirm-hits", type=int, default=3)
    p.add_argument("--map-file", default="/tmp/field_obstacles.json")
    p.add_argument("--clear-map", action="store_true", help="启动时清空持久障碍（默认即清空，保留兼容参数）")
    p.add_argument("--keep-map", action="store_true", help="启动时从 map-file 恢复旧障碍图")
    p.add_argument("--no-vis-log", action="store_true", help="关闭视觉/规划节流运行日志")
    p.add_argument("--no-ros", action="store_true", help="离线调试：不连 ROS2")
    p.add_argument("--lidar-watchdog-cmd", default="", help="雷达静默自动重启命令")
    p.add_argument("--ui-state-file", default=UI_STATE_FILE_DEFAULT)
    p.add_argument("--start-cmd-file", default=START_CMD_FILE_DEFAULT)
    p.add_argument("--clear-flag-file", default=CLEAR_FLAG_FILE_DEFAULT)
    p.add_argument("--web", action="store_true", help="启用内置 8767 网页地图（正式比赛可不传以省资源）")
    p.add_argument("--web-port", type=int, default=8767)
    p.add_argument("--web-host", default="127.0.0.1")
    return p.parse_args()


def main() -> int:
    args = parse_args()
    uart_port = args.uart or find_ch341_port() or ""
    link = SerialLink(uart_port)

    # 双相机自适应：按 USB VID:PID 自动切换原相机(0c45:636b) / 备用相机(0bda:5844) 的霍夫/滤波/HSV档
    cam_w, cam_h = int(args.cam_width), int(args.cam_height)
    cam_idx = -1 if str(args.camera).strip() == "-1" else parse_camera_index(args.camera)
    cam_prof = resolve_camera_profile(cam_idx, forced=args.cam_profile)
    print(f"[brain] 相机参数档: {cam_prof['name']} (usb={cam_prof['usb_id']}, "
          f"ema={cam_prof['ema_alpha']}, ring_r={cam_prof['ring_min_r']}..{cam_prof['ring_max_r']}, "
          f"ring_dist={cam_prof['ring_min_dist']})", flush=True)
    vision = VisionRunner(
        args.hsv_profile, ring1_side=args.ring1_side, cam_profile=cam_prof,
        ring_min_r=args.ring_min_r, ring_max_r=args.ring_max_r,
        ring_min_dist=args.ring_min_dist, ring_param2=args.ring_param2,
    )
    cam = SimpleCamera(cam_idx, width=cam_w, height=cam_h, profile_name=cam_prof["name"]) if cam_idx >= 0 else None

    planner = flp.FieldGridPlanner(
        robot_radius_mm=args.robot_radius_mm,
        lidar_yaw_offset_deg=args.lidar_yaw_offset,
        lidar_offset_x_mm=args.lidar_offset_x,
        lidar_offset_y_mm=args.lidar_offset_y,
        confirm_hits=args.confirm_hits,
    )
    if args.map_file:
        if args.keep_map and not args.clear_map:
            n_loaded = planner.load_persistent_map(args.map_file)
            if n_loaded:
                print(f"[brain] 已恢复持久障碍 {n_loaded} 格", flush=True)
        elif os.path.exists(args.map_file):
            try:
                os.remove(args.map_file)
            except OSError:
                pass
            print("[brain] 启动已清空旧持久障碍缓存", flush=True)

    daemon = flp.FieldNavDaemon(planner, honor_map_lock=True)
    ros_ok = False
    if not args.no_ros:
        try:
            flp._start_ros2_scan_thread(daemon, args.scan_topic)
            ros_ok = True
            daemon.lidar_status = "waiting"
            print(f"[brain] ROS2 {args.scan_topic} 已订阅 (yaw_off={args.lidar_yaw_offset}deg)", flush=True)
        except Exception as exc:
            daemon.lidar_status = "offline"
            print(f"[brain] 警告: ROS2 启动失败，退化静态图: {exc}", flush=True)
    else:
        daemon.lidar_status = "sim"

    mcu_st: Optional[dict] = None
    prev_run_state: Optional[int] = None
    last_mcu_t = 0.0
    start_sent_latch = False
    saw_non_wait = False

    def _robot_running() -> bool:
        # run_state: 0=WAIT(FM_WAIT), 1=RUNNING, 2=DONE, 3=FAULT；非 WAIT 即本轮已启动
        return bool(mcu_st is not None and mcu_st.get("run_state", 0) != 0)

    if args.web:
        start_embedded_web(daemon, args.web_port, args.clear_flag_file, cam,
                           is_running_cb=_robot_running, web_host=args.web_host)
    last_vis_tx_t = 0.0
    last_vis_err_t = 0.0
    last_vis_log_t = 0.0
    last_vis_log_sig = None
    last_ui_write_t = 0.0
    last_save_t = 0.0
    last_saved_ver = planner.persistent_version()
    last_wd_t = 0.0
    wd_running = False
    wd_attempted = False
    wd_done_t = 0.0
    start_mono = time.monotonic()

    def _run_wd(cmd: str):
        nonlocal wd_running, wd_done_t
        try:
            subprocess.run(cmd, shell=True, timeout=20, check=False)
        finally:
            wd_done_t = time.monotonic()
            wd_running = False

    print(f"[{_ts()}] [brain] 就绪: uart={uart_port} cam={cam_idx} web={args.web}", flush=True)
    try:
        while True:
            now = time.monotonic()

            # 1) 收 MCU 0x01 统一状态帧，并直接驱动避障规划
            for mtype, pl in link.read_frames():
                if mtype == FL_MSG_MCU_STATUS:
                    st = decode_mcu_status(pl)
                    if st is not None:
                        mcu_st = st
                        last_mcu_t = now
                        cur_rs = st["run_state"]
                        if cur_rs == 0 and prev_run_state not in (None, 0):
                            planner.clear_persistent_obstacles()
                            daemon.clear_routes()
                            if args.map_file:
                                try:
                                    planner.save_persistent_map(args.map_file)
                                except OSError:
                                    pass
                            last_saved_ver = planner.persistent_version()
                            print(f"[{_ts()}] [brain] MCU 回到 WAIT，已自动清空持久障碍与预览路线", flush=True)
                        if cur_rs != 0:
                            saw_non_wait = True
                        elif saw_non_wait:
                            start_sent_latch = False
                            saw_non_wait = False
                        prev_run_state = cur_rs
                        replies = daemon.handle_pose_goal(st)
                        for rep in replies:
                            obs_cnt = len(planner.persistent_cells())
                            lid_ok_flag = (daemon.lidar_status == "ok")
                            pkt = encode_nav_waypoints(
                                rep["req_id"], rep["plan_seq"],
                                rep["status"], rep["waypoints"],
                                obs_count=obs_cnt, lidar_ok=lid_ok_flag,
                            )
                            link.send(pkt)
                            if not args.no_vis_log:
                                hz_cur, _ = planner.get_scan_health(now_mono=now)
                                print(f"[{_ts()}] [nav] 0x51 req={rep['req_id']} seq={rep['plan_seq']} "
                                      f"st={rep['status']} obs={obs_cnt} lid={int(lid_ok_flag)} "
                                      f"hz={hz_cur:.1f} wps={rep['waypoints']}", flush=True)

            # 2) 检查触屏发车指令（须 MCU 在线+ready_for_start 且本轮未发过 0x04）
            side = poll_start_cmd_file(args.start_cmd_file)
            if side is not None:
                mcu_online_now = (mcu_st is not None) and ((now - last_mcu_t) <= 1.5)
                if not mcu_online_now or not mcu_st.get("ready_for_start") or start_sent_latch:
                    print(f"[{_ts()}] [brain] 忽略触屏发车指令 side={side}："
                          f"online={mcu_online_now} ready={mcu_st.get('ready_for_start') if mcu_st else False} "
                          f"latch={start_sent_latch}", flush=True)
                else:
                    ok = link.send(encode_ui_start(side))
                    if ok:
                        start_sent_latch = True
                        daemon.schedule_start_snapshot(delay_sec=0.5, now=now)
                    print(f"[{_ts()}] [brain] 发送触屏发车 0x04 side={side}({'北' if side == 1 else '南'}) ok={ok}", flush=True)

            daemon.maybe_take_snapshots(now=now)

            # 3) 检查网页清障按钮
            if args.clear_flag_file and os.path.exists(args.clear_flag_file):
                try:
                    os.remove(args.clear_flag_file)
                except OSError:
                    pass
                if _robot_running():
                    print(f"[{_ts()}] [brain] 运行中拒绝清持久障碍（忽略清障标志文件）", flush=True)
                else:
                    planner.clear_persistent_obstacles()
                    if args.map_file:
                        try:
                            planner.save_persistent_map(args.map_file)
                        except OSError:
                            pass
                    last_saved_ver = planner.persistent_version()
                    print(f"[{_ts()}] [brain] 已清空全部持久障碍", flush=True)

            # 4) 按 MCU 需求跑视觉并回发 0x02（idle=5Hz保活省CPU，active=15Hz实时对准）
            vmode = mcu_st["vision_mode"] if (mcu_st and (now - last_mcu_t) < 2.0) else 0
            tcls = mcu_st["target_class"] if mcu_st else 0
            vprof = mcu_st.get("vision_profile", 0) if mcu_st else 0
            vis_period = 0.065 if vmode != 0 else 0.20
            if (now - last_vis_tx_t) >= vis_period:
                cam_ok = cam.is_alive() if cam is not None else False
                if cam is not None and cam_ok and vmode != 0:
                    frame, fts = cam.get_latest()
                    try:
                        res = vision.process(frame, fts, vmode, tcls, profile=vprof)
                    except Exception as exc:
                        if (now - last_vis_err_t) >= 2.0:
                            last_vis_err_t = now
                            print(f"[{_ts()}] [brain] 视觉单帧异常（已兜底不崩）: {exc}", flush=True)
                        res = {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": 0, "stage": 0}
                else:
                    res = {"found": False, "cls": 0, "dx": 0, "dy": 0, "conf": 0, "age_ms": 0, "stage": 0}
                link.send(encode_vision_obs(
                    cam_ok=cam_ok, found=res["found"], detected_class=res["cls"],
                    align_stage=res["stage"], dx_px=res["dx"], dy_px=res["dy"],
                    confidence=res["conf"], frame_age_ms=res["age_ms"],
                    ring_pitch_px=res.get("pitch_px"),
                ))
                if not args.no_vis_log and vmode != 0:
                    sig = (vmode, tcls, vprof, bool(res["found"]), int(res["cls"]))
                    if sig != last_vis_log_sig or (now - last_vis_log_t) >= 0.5:
                        last_vis_log_sig = sig
                        last_vis_log_t = now
                        p_str = f" pitch={res['pitch_px']}" if res.get("pitch_px") else ""
                        print(f"[{_ts()}] [vis] m={vmode} tcls={tcls} p={vprof} found={int(bool(res['found']))} "
                              f"cls={res['cls']} stg={res['stage']} dx={res['dx']} dy={res['dy']} "
                              f"conf={res['conf']} age={res['age_ms']}ms{p_str}", flush=True)
                CAM_DEBUG["res"] = res if vmode != 0 else None
                last_vis_tx_t = now

            # 5) 雷达健康监测 + 看门狗失灵转 usb_replug 提示 + 持久障碍落盘
            hz, scan_age = planner.get_scan_health(now_mono=now)
            if ros_ok:
                if wd_running:
                    daemon.lidar_status = "restarting"
                elif 0.0 <= scan_age <= 5.0 and hz > 0.5:
                    daemon.lidar_status = "ok"
                    wd_attempted = False
                else:
                    silent = scan_age if scan_age >= 0.0 else (now - start_mono)
                    if wd_attempted and (now - wd_done_t) >= 8.0:
                        daemon.lidar_status = "usb_replug"
                    else:
                        daemon.lidar_status = "stale" if silent > 5.0 else "waiting"
                    if args.lidar_watchdog_cmd and silent > 5.0 and (now - last_wd_t) >= 25.0:
                        last_wd_t = now
                        wd_running = True
                        wd_attempted = True
                        daemon.lidar_status = "restarting"
                        threading.Thread(target=_run_wd, args=(args.lidar_watchdog_cmd,), daemon=True).start()

            cur_ver = planner.persistent_version()
            if args.map_file and cur_ver != last_saved_ver and (now - last_save_t) >= 1.0:
                try:
                    planner.save_persistent_map(args.map_file)
                    last_saved_ver = cur_ver
                    last_save_t = now
                except OSError:
                    pass

            # 6) 写 UI 状态文件（5Hz）供 field_ui.py 展示
            if (now - last_ui_write_t) >= 0.20:
                mcu_online = (mcu_st is not None) and ((now - last_mcu_t) <= 1.5)
                sys_h = read_sys_health()
                ui_doc = {
                    "ts": round(time.time(), 3),
                    "mcu_online": mcu_online,
                    "ready_for_start": bool(mcu_online and mcu_st["ready_for_start"]),
                    "run_state": RUN_STATE_NAMES.get(mcu_st["run_state"], "WAIT") if mcu_st else "OFFLINE",
                    "step_idx": mcu_st["step_idx"] if mcu_st else 0,
                    "vision_mode": VISION_MODE_NAMES.get(vmode, "idle"),
                    "task_code": mcu_st["task_code"] if mcu_st else "",
                    "grasp": mcu_st["grasp_cnt"] if mcu_st else 0,
                    "place": mcu_st["place_cnt"] if mcu_st else 0,
                    "place_fail_cnt": mcu_st.get("place_fail_cnt", 0) if mcu_st else 0,
                    "place_fail_last": mcu_st.get("place_fail_last", 0) if mcu_st else 0,
                    "cam_ok": cam.is_alive() if cam is not None else False,
                    "lidar_hz": round(hz, 1),
                    "lidar_status": daemon.lidar_status,
                    "map_locked": daemon.map_locked,
                    "persist_obs": len(planner.persistent_cells()),
                    "mem_pct": sys_h["mem_pct"],
                    "mem_used_mb": sys_h["mem_used_mb"],
                    "mem_total_mb": sys_h["mem_total_mb"],
                }
                try:
                    atomic_write_json(args.ui_state_file, ui_doc)
                except OSError:
                    pass
                last_ui_write_t = now

            time.sleep(0.015 if vmode != 0 else 0.025)
    except KeyboardInterrupt:
        print("\n[brain] 退出", flush=True)
    finally:
        if cam is not None:
            cam.stop()
        link.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
