#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""field_lidar_planner.py — A_FIELD_LIGHT 轻量化 3 步直连避障规划进程

赛题规则对齐：
  - 障碍物在发车前已全部摆好、赛中不移动；
  - 活图（实时点云与 log-odds 命中计数层）全程开放更新（运动门控仍保留防拖尾）；
  - 持久障碍只在两个时刻从活图确认格拍快照并取并集（只增不删，回到 WAIT 清空）：
      ① 发车后 0.5 秒（避开按开关站立的人）；
      ② 补扫完成、单片机置 map_locked 0→1 时；
  - 补扫完成进入场内行进（map_locked=1）后，A* 规划只用持久层且途中不重规划、不触发假 STOP_REPLAN；
  - 雷达断流看门狗：实时统计 /scan 帧率，若连续静默超过阈值自动异步拉起重启脚本，绝不阻塞规划。
"""
from __future__ import annotations

import argparse
from collections import deque
import heapq
import json
import math
import os
import socket
import struct
import subprocess
import threading
import time
from typing import Deque, List, Optional, Sequence, Tuple

# ---- 协议常量（与 MCU App/field_link.h 逐字节对齐） ----
MSG_FIELD_NAV_POSE_GOAL = 0x50
MSG_FIELD_NAV_WAYPOINTS = 0x51
FIELD_NAV_MAX_WAYPOINTS = 8
WP_STATUS_OK = 0
WP_STATUS_STOP_REPLAN = 1
WP_STATUS_NO_PATH = 2

# 0x50 nav_active 字节位域（向后兼容旧 0/1 语义）
NAV_FLAG_ACTIVE = 0x01
NAV_FLAG_MAP_LOCKED = 0x02

# ---- 场地几何默认参数（单位 mm） ----
FIELD_W_MM = 2400
FIELD_H_MM = 2400
CELL_MM = 25                     # 栅格边长 25mm（96x96 格）
GRID_W = FIELD_W_MM // CELL_MM   # 96
GRID_H = FIELD_H_MM // CELL_MM   # 96

# 4 个固定禁区岛 (x0, y0, x1, y1) mm
STATIC_ISLANDS_MM: Tuple[Tuple[int, int, int, int], ...] = (
    (550, 1400, 1000, 1850),
    (1400, 1400, 1850, 1850),
    (550, 550, 1000, 1000),
    (1400, 550, 1850, 1000),
)

# 已知场地固定装置遮罩（转盘 + 扫码板 + 30mm 容差）：只显示在实时点云，不误判为可移动障碍物
KNOWN_FIXTURES_MM: Tuple[Tuple[int, int, int, int], ...] = (
    (970, 2070, 1430, 2400),     # 原料转盘底座
    (2220, 1070, 2400, 1330),    # 东侧二维码板立柱
)
# 转盘实体核心禁行区（按 robot_radius=150mm 膨胀后封住 y>2050, x∈[875,1525]，不挡 (1200,2013) 停靠点）
STATIC_FIXTURES_BLOCKED_MM: Tuple[Tuple[int, int, int, int], ...] = (
    (1025, 2200, 1375, 2400),
)

DEFAULT_START_POSE_NORTH = (2238, 2238, -9000)


def decode_pose_goal_payload(payload: bytes) -> Optional[dict]:
    """解码 MCU 上行 0x50 (20B payload)。"""
    if len(payload) != 20:
        return None
    x_mm, y_mm, yaw_cdeg, gx_mm, gy_mm, req_id, nav_flags = struct.unpack("<iihiiBB", payload)
    return {
        "x_mm": int(x_mm),
        "y_mm": int(y_mm),
        "yaw_cdeg": int(yaw_cdeg),
        "goal_x_mm": int(gx_mm),
        "goal_y_mm": int(gy_mm),
        "req_id": int(req_id),
        "nav_active": int(nav_flags),
    }


def encode_waypoints_payload(req_id: int, plan_seq: int, status: int,
                             waypoints_mm: Sequence[Tuple[int, int]]) -> bytes:
    """编码下行 0x51 (4 + 4*N bytes, N <= 8)。"""
    pts = list(waypoints_mm)[:FIELD_NAV_MAX_WAYPOINTS]
    out = bytearray(struct.pack("<BBBB", req_id & 0xFF, plan_seq & 0xFF, status & 0xFF, len(pts)))
    for x, y in pts:
        xi = max(-32768, min(32767, int(round(x))))
        yi = max(-32768, min(32767, int(round(y))))
        out.extend(struct.pack("<hh", xi, yi))
    return bytes(out)


class FieldGridPlanner:
    """96x96 (25mm) 高精度避障规划器（纯 Python ~5ms）：
    - 25mm 高分辨栅格 + 预计算圆形膨胀偏移；
    - 雷达安装偏心 (lidar_offset_x_mm, lidar_offset_y_mm) 刚体补偿，消除旋转重影；
    - 旋转/高速运动畸变门控，消除补扫旋转 120mm 拖尾；
    - 同帧空间邻域聚类过滤飞点/拖尾噪点；
    - Log-Odds 命中/穿射清空，自动擦除误记鬼影、收紧障碍边界；
    - 转盘/扫码板固定装置遮罩 + A* 走廊居中软代价。
    """

    def __init__(self, *, robot_radius_mm: int = 150, obs_margin_mm: int = 100,
                 wall_margin_mm: int = 140,
                 dyn_ttl_sec: float = 1.5, lidar_yaw_offset_deg: float = 0.0,
                 lidar_offset_x_mm: float = 0.0, lidar_offset_y_mm: float = 0.0,
                 lidar_min_mm: int = 200, lidar_max_mm: int = 2200,
                 confirm_hits: int = 3, confirm_window_sec: float = 2.0,
                 persist_border_mm: int = 100, self_clear_radius_mm: int = 220,
                 cluster_dist_mm: float = 75.0,
                 max_motion_yaw_deg: float = 2.0,
                 max_motion_yaw_rate_dps: float = 15.0,
                 max_motion_pos_mm: float = 25.0,
                 islands_mm: Sequence[Tuple[int, int, int, int]] = STATIC_ISLANDS_MM,
                 fixtures_mm: Sequence[Tuple[int, int, int, int]] = KNOWN_FIXTURES_MM):
        self.robot_radius_mm = int(robot_radius_mm)
        self.obs_margin_mm = max(0, int(obs_margin_mm))
        self.wall_margin_mm = int(wall_margin_mm)
        self.dyn_ttl_sec = float(dyn_ttl_sec)
        self.lidar_yaw_offset_rad = math.radians(lidar_yaw_offset_deg)
        self.lidar_yaw_offset_deg = float(lidar_yaw_offset_deg)
        self.lidar_offset_x_mm = float(lidar_offset_x_mm)
        self.lidar_offset_y_mm = float(lidar_offset_y_mm)
        self.lidar_min_mm = int(lidar_min_mm)
        self.lidar_max_mm = int(lidar_max_mm)
        self.confirm_hits = max(1, int(confirm_hits))
        self.confirm_window_sec = float(confirm_window_sec)
        self.persist_border_mm = int(persist_border_mm)
        self.self_clear_radius_mm = int(self_clear_radius_mm)
        self.cluster_dist_mm = float(cluster_dist_mm)
        self.max_motion_yaw_deg = float(max_motion_yaw_deg)
        self.max_motion_yaw_rate_dps = float(max_motion_yaw_rate_dps)
        self.max_motion_pos_mm = float(max_motion_pos_mm)
        self.islands_mm = tuple(islands_mm)
        self.fixtures_mm = tuple(fixtures_mm)

        n_cells = GRID_W * GRID_H
        self._dyn_ts = [0.0] * n_cells
        self._persist_grid = [False] * n_cells
        self._log_odds = [0] * n_cells
        self._hit_last_ts = [0.0] * n_cells
        self._persist_version = 0

        self._prev_scan_pose: Optional[Tuple[float, float, float, float]] = None
        self._motion_gated_count: int = 0

        self._last_scan_points_m: List[List[float]] = []
        self._last_scan_full_m: List[List[float]] = []
        self._scan_seq: int = 0
        self._scan_wall_t: float = 0.0
        self._scan_mono_hist: Deque[float] = deque(maxlen=40)

        self._static_raw = self._build_rect_mask(tuple(self.islands_mm) + STATIC_FIXTURES_BLOCKED_MM)
        self._island_graze_mask = self._dilate1(self._build_rect_mask(self.islands_mm))
        self._fixture_mask = self._build_rect_mask(self.fixtures_mm)
        self._inflate_offsets = self._build_disk_offsets(self.robot_radius_mm)
        self._obs_inflate_offsets = self._build_disk_offsets(self.robot_radius_mm + self.obs_margin_mm)
        self._lock = threading.Lock()

    @staticmethod
    def _build_rect_mask(rects: Sequence[Tuple[int, int, int, int]]) -> List[bool]:
        raw = [False] * (GRID_W * GRID_H)
        for x0, y0, x1, y1 in rects:
            cx0 = max(0, x0 // CELL_MM)
            cx1 = min(GRID_W - 1, (x1 - 1) // CELL_MM)
            cy0 = max(0, y0 // CELL_MM)
            cy1 = min(GRID_H - 1, (y1 - 1) // CELL_MM)
            for cy in range(cy0, cy1 + 1):
                row = cy * GRID_W
                for cx in range(cx0, cx1 + 1):
                    raw[row + cx] = True
        return raw

    @staticmethod
    def _build_disk_offsets(radius_mm: int) -> Tuple[Tuple[int, int], ...]:
        pad = max(1, math.floor(radius_mm / CELL_MM))
        r2 = float(radius_mm) * float(radius_mm)
        offs = []
        for dy in range(-pad, pad + 1):
            dy_mm = dy * CELL_MM
            for dx in range(-pad, pad + 1):
                dx_mm = dx * CELL_MM
                if dx_mm * dx_mm + dy_mm * dy_mm <= r2:
                    offs.append((dx, dy))
        return tuple(offs)

    @staticmethod
    def mm_to_cell(x_mm: float, y_mm: float) -> Tuple[int, int]:
        cx = max(0, min(GRID_W - 1, int(x_mm // CELL_MM)))
        cy = max(0, min(GRID_H - 1, int(y_mm // CELL_MM)))
        return cx, cy

    @staticmethod
    def cell_to_mm(cx: int, cy: int) -> Tuple[int, int]:
        return cx * CELL_MM + CELL_MM // 2, cy * CELL_MM + CELL_MM // 2

    def mark_circle_obstacle(self, ox_mm: float, oy_mm: float, radius_mm: float,
                             now: Optional[float] = None, persistent: bool = False) -> None:
        """写入圆形障碍（persistent=True 时写入持久记忆层，否则仅写动态层）。"""
        ts = time.monotonic() if now is None else now
        r = max(0.0, float(radius_mm))
        cx0 = max(0, int((ox_mm - r) // CELL_MM))
        cx1 = min(GRID_W - 1, int((ox_mm + r) // CELL_MM))
        cy0 = max(0, int((oy_mm - r) // CELL_MM))
        cy1 = min(GRID_H - 1, int((oy_mm + r) // CELL_MM))
        r2 = (r + CELL_MM * 0.5) ** 2
        with self._lock:
            changed = False
            for cy in range(cy0, cy1 + 1):
                py = cy * CELL_MM + CELL_MM * 0.5
                row = cy * GRID_W
                for cx in range(cx0, cx1 + 1):
                    px = cx * CELL_MM + CELL_MM * 0.5
                    if (px - ox_mm) ** 2 + (py - oy_mm) ** 2 <= r2:
                        idx = row + cx
                        self._dyn_ts[idx] = ts
                        if persistent and not self._static_raw[idx]:
                            self._log_odds[idx] = 12
                            if not self._persist_grid[idx]:
                                self._persist_grid[idx] = True
                                changed = True
            if changed:
                self._persist_version += 1

    def clear_persistent_obstacles(self) -> None:
        n_cells = GRID_W * GRID_H
        with self._lock:
            self._persist_grid = [False] * n_cells
            self._log_odds = [0] * n_cells
            self._hit_last_ts = [0.0] * n_cells
            self._dyn_ts = [0.0] * n_cells
            self._prev_scan_pose = None
            self._persist_version += 1

    def persistent_version(self) -> int:
        with self._lock:
            return self._persist_version

    def persistent_cells(self) -> List[List[int]]:
        with self._lock:
            return [[idx % GRID_W, idx // GRID_W]
                    for idx, flag in enumerate(self._persist_grid) if flag]

    def dynamic_cells(self, now: Optional[float] = None) -> List[List[int]]:
        ts = time.monotonic() if now is None else now
        cutoff = ts - self.dyn_ttl_sec
        with self._lock:
            return [[idx % GRID_W, idx // GRID_W]
                    for idx, t in enumerate(self._dyn_ts)
                    if t > 0.0 and t >= cutoff and not self._persist_grid[idx]]

    def save_persistent_map(self, path: str) -> None:
        cells = self.persistent_cells()
        tmp = f"{path}.tmp"
        data = {"cell_mm": CELL_MM, "grid_w": GRID_W, "grid_h": GRID_H,
                "saved_at": round(time.time(), 3), "cells": cells}
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(data, f, separators=(",", ":"))
        os.replace(tmp, path)

    def load_persistent_map(self, path: str) -> int:
        if not path or not os.path.exists(path):
            return 0
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
        except Exception:
            return 0
        file_cell_mm = int(data.get("cell_mm", CELL_MM))
        scale = max(1, file_cell_mm // CELL_MM) if file_cell_mm >= CELL_MM and file_cell_mm % CELL_MM == 0 else 1
        loaded = 0
        with self._lock:
            for item in data.get("cells", []):
                if isinstance(item, (list, tuple)) and len(item) == 2:
                    bcx, bcy = int(item[0]), int(item[1])
                    for dy in range(scale):
                        for dx in range(scale):
                            cx, cy = bcx * scale + dx, bcy * scale + dy
                            if 0 <= cx < GRID_W and 0 <= cy < GRID_H:
                                idx = cy * GRID_W + cx
                                if not self._static_raw[idx] and not self._fixture_mask[idx] and not self._persist_grid[idx]:
                                    self._persist_grid[idx] = True
                                    self._log_odds[idx] = 12
                                    loaded += 1
            if loaded:
                self._persist_version += 1
        return loaded

    def get_scan_health(self, now_mono: Optional[float] = None) -> Tuple[float, float]:
        """返回 (scan_hz, scan_age_s)；未收到过扫描时返回 (0.0, -1.0)。"""
        now_m = time.monotonic() if now_mono is None else now_mono
        with self._lock:
            if not self._scan_mono_hist:
                return 0.0, -1.0
            age = max(0.0, now_m - self._scan_mono_hist[-1])
            recent = [t for t in self._scan_mono_hist if (now_m - t) <= 2.0]
            if len(recent) >= 2:
                dt = recent[-1] - recent[0]
                hz = (len(recent) - 1) / dt if dt > 0.05 else 0.0
            elif len(recent) == 1 and age < 1.5:
                hz = 1.0
            else:
                hz = 0.0
            return round(hz, 1), round(age, 2)

    def get_latest_scan_m(self) -> Tuple[List[List[float]], List[List[float]], int, float]:
        with self._lock:
            return (list(self._last_scan_points_m), list(self._last_scan_full_m),
                    self._scan_seq, self._scan_wall_t)

    def snapshot_persistent(self) -> int:
        """把当前活图中已确认（log_odds >= 2*confirm_hits）的格子并入持久层（只增不删）。"""
        hit_thresh = self.confirm_hits * 2
        added = 0
        with self._lock:
            for idx, lo in enumerate(self._log_odds):
                if (lo >= hit_thresh and not self._persist_grid[idx]
                        and not self._static_raw[idx]
                        and not self._fixture_mask[idx]
                        and not self._island_graze_mask[idx]):
                    self._persist_grid[idx] = True
                    added += 1
            if added:
                self._persist_version += 1
        return added

    def ingest_scan(self, pose_x_mm: float, pose_y_mm: float, pose_yaw_deg: float,
                    ranges_m: Sequence[float], angle_min: float, angle_inc: float,
                    now: Optional[float] = None, map_locked: bool = False,
                    snapshot_only: bool = False) -> int:
        """高精度 LaserScan 建图：
        1. 按车身安装偏心 (lidar_offset_x_mm, lidar_offset_y_mm) 精确投影至场地系；
        2. 旋转/快移畸变门控：角速/位移超阈值仅刷点云不污染地图；
        3. 同帧空间邻域滤波：剔除单束飞点/边缘拖尾；
        4. Log-Odds 命中(+2) + 射线穿射清空(-2)：边界锐利、瞬时鬼影/离开人员 0.4s 内消除；
        5. snapshot_only=True 时仅持续更新活图(_dyn_ts/_log_odds)，持久层由 snapshot_persistent() 在两个指定时刻写入；
        6. 排除静态岛、转盘与扫码板固定装置。"""
        ts = time.monotonic() if now is None else now
        car_yaw_rad = math.radians(pose_yaw_deg)
        cos_c, sin_c = math.cos(car_yaw_rad), math.sin(car_yaw_rad)
        lx = pose_x_mm + self.lidar_offset_x_mm * cos_c - self.lidar_offset_y_mm * sin_c
        ly = pose_y_mm + self.lidar_offset_x_mm * sin_c + self.lidar_offset_y_mm * cos_c
        yaw_rad = car_yaw_rad + self.lidar_yaw_offset_rad

        points_m: List[List[float]] = []
        full_m: List[List[float]] = []
        valid_rays: List[Tuple[int, float, float, float]] = []  # (i, d_mm, wx, wy)

        for i, rm in enumerate(ranges_m):
            if not math.isfinite(rm):
                continue
            d_mm = rm * 1000.0
            if d_mm < self.lidar_min_mm or d_mm > 16000.0:
                continue
            ang = yaw_rad + angle_min + i * angle_inc
            wx = lx + d_mm * math.cos(ang)
            wy = ly + d_mm * math.sin(ang)
            fx = round(wx * 0.001, 3)
            fy = round(wy * 0.001, 3)
            full_m.append([fx, fy])
            if 0.0 <= wx < FIELD_W_MM and 0.0 <= wy < FIELD_H_MM:
                points_m.append([fx, fy])
            valid_rays.append((i, d_mm, wx, wy))

        hits = 0
        b_lo = float(self.persist_border_mm)
        b_hi_x = float(FIELD_W_MM - self.persist_border_mm)
        b_hi_y = float(FIELD_H_MM - self.persist_border_mm)
        hit_thresh = self.confirm_hits * 2
        log_odds_cap = max(8, hit_thresh + 2)

        with self._lock:
            # 1) 运动/旋转畸变门控（补扫快速转弯时不写入模糊障碍）
            motion_gated = False
            if self._prev_scan_pose is not None:
                px0, py0, pyaw0, pt0 = self._prev_scan_pose
                dt = ts - pt0
                if 0.0 < dt < 0.5:
                    dyaw = abs(((pose_yaw_deg - pyaw0 + 180.0) % 360.0) - 180.0)
                    dpos = math.hypot(pose_x_mm - px0, pose_y_mm - py0)
                    if (dyaw > self.max_motion_yaw_deg
                            or (dyaw / dt) > self.max_motion_yaw_rate_dps
                            or dpos > self.max_motion_pos_mm):
                        motion_gated = True
                        self._motion_gated_count += 1
            self._prev_scan_pose = (pose_x_mm, pose_y_mm, pose_yaw_deg, ts)

            if (snapshot_only or not map_locked) and not motion_gated and valid_rays:
                n_total = len(ranges_m)
                n_valid = len(valid_rays)
                use_cluster = (n_total >= 5 and n_valid >= 2)
                c_dist2 = self.cluster_dist_mm * self.cluster_dist_mm

                # 2) 同帧空间邻域滤波（剔除单束飞点/混合像素拖尾）
                supported = [True] * n_valid
                if use_cluster:
                    for k in range(n_valid):
                        ik, _, xk, yk = valid_rays[k]
                        ok = False
                        for off in (-2, -1, 1, 2):
                            nb = valid_rays[(k + off) % n_valid]
                            di = abs(nb[0] - ik)
                            if di > 2 and (n_total - di) > 2:
                                continue
                            dx = nb[2] - xk
                            dy = nb[3] - yk
                            if dx * dx + dy * dy <= c_dist2:
                                ok = True
                                break
                        supported[k] = ok

                hit_in_scan = set()
                cleared_in_scan = set()
                persist_changed = False

                # 3) 先写入本帧空间聚类确认的命中格 (+2 log-odds)
                for k, (_, d_mm, wx, wy) in enumerate(valid_rays):
                    if not supported[k] or d_mm > self.lidar_max_mm:
                        continue
                    if 60.0 <= wx <= (FIELD_W_MM - 60.0) and 60.0 <= wy <= (FIELD_H_MM - 60.0):
                        cx = int(wx // CELL_MM)
                        cy = int(wy // CELL_MM)
                        if 0 <= cx < GRID_W and 0 <= cy < GRID_H:
                            idx = cy * GRID_W + cx
                            if self._fixture_mask[idx] or self._island_graze_mask[idx]:
                                continue
                            self._dyn_ts[idx] = ts
                            hits += 1
                            if (not self._static_raw[idx]
                                    and d_mm >= self.self_clear_radius_mm
                                    and b_lo <= wx <= b_hi_x and b_lo <= wy <= b_hi_y
                                    and idx not in hit_in_scan):
                                hit_in_scan.add(idx)
                                if (not self._persist_grid[idx]
                                        and (ts - self._hit_last_ts[idx]) > self.confirm_window_sec):
                                    self._log_odds[idx] = 2
                                else:
                                    self._log_odds[idx] = min(log_odds_cap, self._log_odds[idx] + 2)
                                self._hit_last_ts[idx] = ts
                                if (not snapshot_only) and self._log_odds[idx] >= hit_thresh and not self._persist_grid[idx]:
                                    self._persist_grid[idx] = True
                                    persist_changed = True

                # 4) 射线自由空间穿射清空 (-2 log-odds，距端点留 75mm 保护，绝不侵蚀真实表面)
                #    只对有命中/潜在占用的单元格减分，保持极低 CPU 开销
                for k, (_, d_mm, wx, wy) in enumerate(valid_rays):
                    if not supported[k]:
                        continue
                    clear_dist = min(d_mm - 75.0, float(self.lidar_max_mm))
                    if clear_dist <= self.self_clear_radius_mm:
                        continue
                    steps = int(clear_dist // CELL_MM)
                    if steps <= 0:
                        continue
                    ux = (wx - lx) / d_mm
                    uy = (wy - ly) / d_mm
                    s0 = max(1, int(self.self_clear_radius_mm // CELL_MM))
                    for s in range(s0, steps + 1):
                        rx = lx + ux * (s * CELL_MM)
                        ry = ly + uy * (s * CELL_MM)
                        if not (b_lo <= rx <= b_hi_x and b_lo <= ry <= b_hi_y):
                            continue
                        cx = int(rx // CELL_MM)
                        cy = int(ry // CELL_MM)
                        idx = cy * GRID_W + cx
                        if idx in hit_in_scan or idx in cleared_in_scan:
                            continue
                        if self._log_odds[idx] > -4 or ((not snapshot_only) and self._persist_grid[idx]):
                            cleared_in_scan.add(idx)
                            self._log_odds[idx] = max(-4, self._log_odds[idx] - 2)
                            if (not snapshot_only) and self._persist_grid[idx] and self._log_odds[idx] <= 0:
                                self._persist_grid[idx] = False
                                persist_changed = True

                if persist_changed:
                    self._persist_version += 1

            self._last_scan_points_m = points_m
            self._last_scan_full_m = full_m
            self._scan_seq += 1
            self._scan_wall_t = time.time()
            self._scan_mono_hist.append(ts)
        return hits

    def build_inflated_blocked(self, now: Optional[float] = None,
                               ignore_dynamic: bool = False,
                               use_obs_margin: bool = True,
                               goal_mm: Optional[Tuple[float, float]] = None,
                               start_mm: Optional[Tuple[float, float]] = None) -> List[bool]:
        """构建阻挡图（分层膨胀）：
        - 静态黄岛（精确已知坐标，无扫描误差）按 robot_radius_mm(150mm) 膨胀，保证 400mm 车道恒可通；
        - 雷达扫描障碍按 robot_radius_mm + obs_margin_mm(默认 250mm) 膨胀吸收扫描误差；
          use_obs_margin=False 为二档回退（150mm），仅在一档无路可走时启用；
        - start_mm 非空时起点放行：起点为圆心、robot_radius_mm 为半径的圆内，雷达膨胀层不再标挡
          （车自身位置附近的臂/刚放的料/车体回波是假障碍）；墙边与静态膨胀已先叠好，不被放行。
        """
        ts = time.monotonic() if now is None else now
        cutoff = ts - self.dyn_ttl_sec
        wall_pad = max(0, math.floor(self.wall_margin_mm / CELL_MM))
        n_cells = GRID_W * GRID_H

        scan_raw = [False] * n_cells
        with self._lock:
            for idx in range(n_cells):
                if self._persist_grid[idx]:
                    scan_raw[idx] = True
                elif not ignore_dynamic:
                    t = self._dyn_ts[idx]
                    if t > 0.0 and t >= cutoff:
                        scan_raw[idx] = True

        blocked = [False] * n_cells
        if wall_pad > 0:
            for cy in range(GRID_H):
                row = cy * GRID_W
                if cy < wall_pad or cy >= GRID_H - wall_pad:
                    blocked[row:row + GRID_W] = [True] * GRID_W
                else:
                    blocked[row:row + wall_pad] = [True] * wall_pad
                    blocked[row + GRID_W - wall_pad:row + GRID_W] = [True] * wall_pad
            # 回启停区目标深入 300x300 角内（如 2272,2258 / 2272,142），仅在该角区把墙边距放宽到 100mm(4格)
            if goal_mm is not None and goal_mm[0] >= 2100.0 and (goal_mm[1] >= 2100.0 or goal_mm[1] <= 300.0):
                home_pad = min(wall_pad, max(0, math.floor(100.0 / CELL_MM)))
                x_cut = int(2050 // CELL_MM)
                if goal_mm[1] >= 2100.0:
                    y0_h, y1_h = int(2050 // CELL_MM), GRID_H - home_pad
                else:
                    y0_h, y1_h = home_pad, int(350 // CELL_MM) + 1
                for cy in range(y0_h, y1_h):
                    row = cy * GRID_W
                    for cx in range(x_cut, GRID_W - home_pad):
                        blocked[row + cx] = False

        offs_static = self._inflate_offsets
        for idx, is_obs in enumerate(self._static_raw):
            if not is_obs:
                continue
            cx = idx % GRID_W
            cy = idx // GRID_W
            for dx, dy in offs_static:
                nx = cx + dx
                ny = cy + dy
                if 0 <= nx < GRID_W and 0 <= ny < GRID_H:
                    blocked[ny * GRID_W + nx] = True

        free_near_start = None
        if start_mm is not None:
            scx, scy = self.mm_to_cell(*start_mm)
            pad = max(1, math.floor(self.robot_radius_mm / CELL_MM))
            r2 = float(self.robot_radius_mm) ** 2
            free_near_start = set()
            for dy in range(-pad, pad + 1):
                for dx in range(-pad, pad + 1):
                    nx, ny = scx + dx, scy + dy
                    if 0 <= nx < GRID_W and 0 <= ny < GRID_H:
                        px, py = self.cell_to_mm(nx, ny)
                        if (px - start_mm[0]) ** 2 + (py - start_mm[1]) ** 2 <= r2:
                            free_near_start.add(ny * GRID_W + nx)

        offs_scan = self._obs_inflate_offsets if use_obs_margin else self._inflate_offsets
        for idx, is_obs in enumerate(scan_raw):
            if not is_obs:
                continue
            cx = idx % GRID_W
            cy = idx // GRID_W
            for dx, dy in offs_scan:
                nx = cx + dx
                ny = cy + dy
                if 0 <= nx < GRID_W and 0 <= ny < GRID_H:
                    nidx = ny * GRID_W + nx
                    # 起点放行：圆内尚未被墙/静态膨胀挡住的格子，雷达膨胀层不再标挡
                    if free_near_start is not None and nidx in free_near_start and not blocked[nidx]:
                        continue
                    blocked[nidx] = True
        return blocked

    @staticmethod
    def _nearest_free(blocked: Sequence[bool], cx: int, cy: int, max_r: int = 12) -> Optional[Tuple[int, int]]:
        if not blocked[cy * GRID_W + cx]:
            return cx, cy
        best = None
        best_d2 = 10 ** 9
        for r in range(1, max_r + 1):
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if abs(dx) != r and abs(dy) != r:
                        continue
                    nx, ny = cx + dx, cy + dy
                    if 0 <= nx < GRID_W and 0 <= ny < GRID_H and not blocked[ny * GRID_W + nx]:
                        d2 = dx * dx + dy * dy
                        if d2 < best_d2:
                            best_d2 = d2
                            best = (nx, ny)
            if best is not None:
                return best
        return None

    @staticmethod
    def _line_free(blocked: Sequence[bool], a: Tuple[int, int], b: Tuple[int, int]) -> bool:
        x0, y0 = a
        x1, y1 = b
        steps = max(abs(x1 - x0), abs(y1 - y0), 1) * 2
        for i in range(steps + 1):
            t = i / steps
            cx = int(round(x0 + (x1 - x0) * t))
            cy = int(round(y0 + (y1 - y0) * t))
            if not (0 <= cx < GRID_W and 0 <= cy < GRID_H) or blocked[cy * GRID_W + cx]:
                return False
        return True

    def polyline_is_clear(self, pose_mm: Tuple[float, float],
                          waypoints_mm: Sequence[Tuple[int, int]],
                          now: Optional[float] = None,
                          ignore_dynamic: bool = False) -> bool:
        if not waypoints_mm:
            return True
        blocked = self.build_inflated_blocked(now=now, ignore_dynamic=ignore_dynamic)
        pts = [self.mm_to_cell(pose_mm[0], pose_mm[1])] + [self.mm_to_cell(x, y) for x, y in waypoints_mm]
        for a, b in zip(pts, pts[1:]):
            if not self._line_free(blocked, a, b):
                return False
        return True

    def plan(self, start_mm: Tuple[float, float], goal_mm: Tuple[float, float],
             now: Optional[float] = None, ignore_dynamic: bool = False) -> Optional[List[Tuple[int, int]]]:
        """两档安全规划：一档对雷达扫描障碍叠加 obs_margin_mm 扫描误差余量（默认 150+100=250mm）；
        若一档无路可走，自动退回二档紧边界（150mm），避免扫描误差贴路口导致假 NO_PATH。"""
        wps = self._plan_on_blocked(
            start_mm, goal_mm,
            self.build_inflated_blocked(now=now, ignore_dynamic=ignore_dynamic, use_obs_margin=True,
                                        goal_mm=goal_mm, start_mm=start_mm),
        )
        if wps is not None or self.obs_margin_mm <= 0:
            return wps
        return self._plan_on_blocked(
            start_mm, goal_mm,
            self.build_inflated_blocked(now=now, ignore_dynamic=ignore_dynamic, use_obs_margin=False,
                                        goal_mm=goal_mm, start_mm=start_mm),
        )

    @staticmethod
    def _dilate1(mask: Sequence[bool]) -> List[bool]:
        out = [False] * (GRID_W * GRID_H)
        for cy in range(1, GRID_H - 1):
            row = cy * GRID_W
            for cx in range(1, GRID_W - 1):
                idx = row + cx
                if not mask[idx] and (mask[idx - 1] or mask[idx + 1]
                                      or mask[idx - GRID_W] or mask[idx + GRID_W]):
                    out[idx] = True
        return out

    def _plan_on_blocked(self, start_mm: Tuple[float, float], goal_mm: Tuple[float, float],
                         blocked: Sequence[bool]) -> Optional[List[Tuple[int, int]]]:
        sc = self._nearest_free(blocked, *self.mm_to_cell(*start_mm))
        gc = self._nearest_free(blocked, *self.mm_to_cell(*goal_mm))
        if sc is None or gc is None:
            return None

        # 硬约束：仅允许 4 向正交搜索（东/西/南/北），禁止任何斜向步进或斜线剪枝
        near_obs = self._dilate1(blocked)
        layer1 = [b or n1 for b, n1 in zip(blocked, near_obs)]
        if sc == gc:
            pruned = [sc]
        else:
            s_idx = sc[1] * GRID_W + sc[0]
            g_idx = gc[1] * GRID_W + gc[0]
            n_cells = GRID_W * GRID_H
            near_obs2 = self._dilate1(layer1)
            layer2 = [b or n2 for b, n2 in zip(layer1, near_obs2)]
            near_obs3 = self._dilate1(layer2)

            g_cost = [math.inf] * n_cells
            parent = [-1] * n_cells
            parent_dir = [-1] * n_cells
            g_cost[s_idx] = 0.0
            heap: List[Tuple[float, int]] = [(float(abs(gc[0] - sc[0]) + abs(gc[1] - sc[1])), s_idx)]
            dirs = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0))

            found = False
            while heap:
                _, u = heapq.heappop(heap)
                if u == g_idx:
                    found = True
                    break
                ux, uy = u % GRID_W, u // GRID_W
                gu = g_cost[u]
                pdir = parent_dir[u]
                for d_i, (dx, dy, step_c) in enumerate(dirs):
                    nx, ny = ux + dx, uy + dy
                    if not (0 <= nx < GRID_W and 0 <= ny < GRID_H):
                        continue
                    v = ny * GRID_W + nx
                    if blocked[v]:
                        continue
                    in_cross_ctr = ((nx in (47, 48) and 16 <= ny < 80)
                                    or (ny in (47, 48) and 16 <= nx < 80))
                    if near_obs[v]:
                        soft = 0.55
                    elif in_cross_ctr:
                        soft = 0.0
                    elif near_obs2[v]:
                        soft = 0.30
                    elif near_obs3[v]:
                        soft = 0.12
                    else:
                        soft = 0.0
                    if nx < 16 or nx >= 80 or ny < 16 or ny >= 80:
                        soft += 0.18
                    turn_pen = 0.25 if (pdir != -1 and pdir != d_i) else 0.0
                    ng = gu + step_c + soft + turn_pen
                    if ng < g_cost[v]:
                        g_cost[v] = ng
                        parent[v] = u
                        parent_dir[v] = d_i
                        h_manh = float(abs(gc[0] - nx) + abs(gc[1] - ny))
                        heapq.heappush(heap, (ng + h_manh, v))

            if not found:
                return None

            raw_cells: List[Tuple[int, int]] = []
            cur = g_idx
            while cur >= 0:
                raw_cells.append((cur % GRID_W, cur // GRID_W))
                cur = parent[cur]
            raw_cells.reverse()

        def _ortho_free(mask: Sequence[bool], a: Tuple[int, int], b: Tuple[int, int]) -> bool:
            if a[0] != b[0] and a[1] != b[1]:
                return False
            return self._line_free(mask, a, b)

        def _mid_free(mask: Sequence[bool], a: Tuple[int, int], b: Tuple[int, int],
                      skip: Sequence[Tuple[int, int]]) -> bool:
            """与 _line_free 同一采样的通行检查，但不查 skip 里的格子（起终点所在格可被占）。"""
            steps = max(abs(b[0] - a[0]), abs(b[1] - a[1]), 1) * 2
            for i in range(steps + 1):
                t = i / steps
                c = (int(round(a[0] + (b[0] - a[0]) * t)), int(round(a[1] + (b[1] - a[1]) * t)))
                if c not in skip and mask[c[1] * GRID_W + c[0]]:
                    return False
            return True

        def _compress_ortho_cells(cells: Sequence[Tuple[int, int]]) -> List[Tuple[int, int]]:
            if len(cells) <= 2:
                return list(cells)
            out: List[Tuple[int, int]] = [cells[0]]
            for p in cells[1:]:
                if p == out[-1]:
                    continue
                if len(out) >= 2:
                    a, b = out[-2], out[-1]
                    if (a[0] == b[0] == p[0]) or (a[1] == b[1] == p[1]):
                        out[-1] = p
                        continue
                out.append(p)
            return out

        def _simplify_ortho(cells: Sequence[Tuple[int, int]], mask: Sequence[bool]) -> List[Tuple[int, int]]:
            cur_pts = _compress_ortho_cells(cells)
            changed = True
            while changed:
                changed = False
                # 先合并共线且无障碍的跨段
                if len(cur_pts) >= 3:
                    nxt: List[Tuple[int, int]] = [cur_pts[0]]
                    idx_i = 0
                    while idx_i < len(cur_pts) - 1:
                        best_j = idx_i + 1
                        for idx_j in range(len(cur_pts) - 1, idx_i + 1, -1):
                            if _ortho_free(mask, cur_pts[idx_i], cur_pts[idx_j]):
                                best_j = idx_j
                                break
                        nxt.append(cur_pts[best_j])
                        if best_j > idx_i + 1:
                            changed = True
                        idx_i = best_j
                    cur_pts = _compress_ortho_cells(nxt)
                # 仅允许轴对齐直角拐点折叠（(a[0], d[1]) 或 (d[0], a[1])），严禁任意斜线
                if len(cur_pts) >= 4:
                    for k in range(len(cur_pts) - 3):
                        a, _, _, d = cur_pts[k], cur_pts[k + 1], cur_pts[k + 2], cur_pts[k + 3]
                        cands = [(a[0], d[1]), (d[0], a[1])]
                        # 若起末恰好共线亦可直接拉直
                        if a[0] == d[0] or a[1] == d[1]:
                            if _ortho_free(mask, a, d):
                                cur_pts[k + 1:k + 3] = []
                                cur_pts = _compress_ortho_cells(cur_pts)
                                changed = True
                                break
                        for mid in cands:
                            if (0 <= mid[0] < GRID_W and 0 <= mid[1] < GRID_H
                                    and not mask[mid[1] * GRID_W + mid[0]]
                                    and _ortho_free(mask, a, mid)
                                    and _ortho_free(mask, mid, d)):
                                cur_pts[k + 1:k + 3] = [mid]
                                cur_pts = _compress_ortho_cells(cur_pts)
                                changed = True
                                break
                        if changed:
                            break
            return cur_pts

        # 走廊居中防切角正交化简：外走廊优先远离 25mm(layer1)，再在 blocked 下消去多余折线
        if sc != gc:
            prune_mask = (layer1 if (not layer1[s_idx] and not layer1[g_idx]) else blocked)
            pruned = _simplify_ortho(raw_cells, prune_mask)
            if prune_mask is not blocked:
                pruned = _simplify_ortho(pruned, blocked)

        sx_i, sy_i = int(round(start_mm[0])), int(round(start_mm[1]))
        gx_c, gy_c = self.mm_to_cell(*goal_mm)
        goal_cell_free = not blocked[gy_c * GRID_W + gx_c]
        end_xy = (
            (int(round(goal_mm[0])), int(round(goal_mm[1])))
            if goal_cell_free
            else self.cell_to_mm(*gc)
        )
        ex_i, ey_i = end_xy

        def _snap_lane_val(v: int) -> int:
            return 1200 if 1175 <= v <= 1225 else v

        def _build_exact_ortho_wps(
            cell_corners: Sequence[Tuple[int, int]],
            snap_lanes: bool,
            snap_end: bool = True,
        ) -> Optional[List[Tuple[int, int]]]:
            if len(cell_corners) <= 1:
                cs = self.mm_to_cell(sx_i, sy_i)
                ce = self.mm_to_cell(ex_i, ey_i)
                if sx_i == ex_i or sy_i == ey_i:
                    return [(ex_i, ey_i)] if _mid_free(blocked, cs, ce, [cs, ce]) else None
                # 同一格内存在非共线偏差：若可直交转折，优先选安全直角拐点
                for mid in ((sx_i, ey_i), (ex_i, sy_i)):
                    mc = self.mm_to_cell(*mid)
                    if (0 <= mc[0] < GRID_W and 0 <= mc[1] < GRID_H
                            and not blocked[mc[1] * GRID_W + mc[0]]
                            and _mid_free(blocked, cs, mc, [cs])
                            and _mid_free(blocked, mc, ce, [ce])):
                        return [mid, (ex_i, ey_i)]
                return None

            segs_axis: List[str] = []
            segs_val: List[int] = []
            for a, b in zip(cell_corners[:-1], cell_corners[1:]):
                ax_mm, ay_mm = self.cell_to_mm(*a)
                if a[1] == b[1]:
                    segs_axis.append("H")
                    segs_val.append(_snap_lane_val(ay_mm) if snap_lanes else ay_mm)
                else:
                    segs_axis.append("V")
                    segs_val.append(_snap_lane_val(ax_mm) if snap_lanes else ax_mm)

            # 首段贴合起点精确坐标、末段贴合终点精确坐标，消除一切微小斜边
            segs_val[0] = sy_i if segs_axis[0] == "H" else sx_i
            if snap_end:
                segs_val[-1] = ey_i if segs_axis[-1] == "H" else ex_i

            out_wps: List[Tuple[int, int]] = []
            for idx_s in range(len(segs_axis) - 1):
                a0, v0 = segs_axis[idx_s], segs_val[idx_s]
                a1, v1 = segs_axis[idx_s + 1], segs_val[idx_s + 1]
                if a0 == a1:
                    continue
                pt = (v1, v0) if a0 == "H" else (v0, v1)
                if not out_wps:
                    if pt != (sx_i, sy_i):
                        out_wps.append(pt)
                elif pt != out_wps[-1]:
                    out_wps.append(pt)
            # 不贴末段时末点留在栅格车道上（与终点同 x 或同 y），终点本身不进拐点表
            end_pt = (ex_i, ey_i) if snap_end else (
                (ex_i, segs_val[-1]) if segs_axis[-1] == "H" else (segs_val[-1], ey_i))
            if not out_wps or out_wps[-1] != end_pt:
                out_wps.append(end_pt)

            # 去重合并连续共线拐点（同时保持所有线段严格正交）
            merged: List[Tuple[int, int]] = []
            full = [(sx_i, sy_i)] + out_wps
            clean: List[Tuple[int, int]] = [full[0]]
            for pt in full[1:]:
                if pt == clean[-1]:
                    continue
                if len(clean) >= 2:
                    p0, p1 = clean[-2], clean[-1]
                    if (p0[0] == p1[0] == pt[0]) or (p0[1] == p1[1] == pt[1]):
                        clean[-1] = pt
                        continue
                clean.append(pt)
            merged = clean[1:]
            if not merged:
                merged = [(ex_i, ey_i)]

            # 硬检验：所有相邻点对（含起点到第 1 拐点）必须严格同 x 或同 y，且无障碍穿过；
            # 首段跳过起点格、末段跳过终点格（起终点所在格可被占），只查中间格
            check_pts = [(sx_i, sy_i)] + merged
            bad_seg = -1
            for k_seg, (pa, pb) in enumerate(zip(check_pts, check_pts[1:])):
                skip: List[Tuple[int, int]] = []
                if k_seg == 0:
                    skip.append(self.mm_to_cell(sx_i, sy_i))
                if k_seg == len(check_pts) - 2:
                    skip.append(self.mm_to_cell(*pb))
                if ((pa[0] != pb[0] and pa[1] != pb[1])
                        or not _mid_free(blocked, self.mm_to_cell(*pa), self.mm_to_cell(*pb), skip)):
                    bad_seg = k_seg
                    break
            if bad_seg < 0:
                return merged
            # 末段贴不上（单段路线两头都要贴、或贴出的末段压格）且终点格本身空闲：不贴末段重生成一次，
            # 末点留在栅格车道上、终点本身不进拐点表（与终点残差小于一格）。
            # 终点格已被占时保持原流程（一档出不了路线就退二档），"一档停在最近自由格"的既有行为不变
            if snap_end and goal_cell_free and bad_seg == len(check_pts) - 2:
                return _build_exact_ortho_wps(cell_corners, snap_lanes, snap_end=False)
            return None

        wps = _build_exact_ortho_wps(pruned, snap_lanes=True)
        if wps is None:
            wps = _build_exact_ortho_wps(pruned, snap_lanes=False)
        if wps is None or len(wps) > FIELD_NAV_MAX_WAYPOINTS:
            return None
        return wps


class FieldNavDaemon:
    """UDP 状态协调器：收 0x50 JSON -> 按需规划/监测重规划 -> 发 0x51 JSON + 导出 viewer 快照。"""

    def __init__(self, planner: FieldGridPlanner, *,
                 listen_addr: Tuple[str, int] = ("127.0.0.1", 19550),
                 reply_addr: Tuple[str, int] = ("127.0.0.1", 19551),
                 replan_cooldown_sec: float = 0.25,
                 honor_map_lock: bool = True):
        self.planner = planner
        self.listen_addr = listen_addr
        self.reply_addr = reply_addr
        self.replan_cooldown_sec = replan_cooldown_sec
        self.honor_map_lock = bool(honor_map_lock)

        self.latest_pose: Optional[dict] = None
        self.last_pose_wall_t: float = 0.0
        self.map_locked: bool = False
        self.run_active: bool = False  # 仅作状态观测（不再阻断活图更新）
        self._prev_run_state: Optional[int] = None
        self._prev_map_locked: bool = False
        self._start_snapshot_due_t: Optional[float] = None
        self._start_snapshot_taken: bool = False
        self.lidar_status: str = "init"
        self.active_req_id: int = 0
        self.plan_seq: int = 0
        self.last_status: int = WP_STATUS_OK
        self.active_wps: List[Tuple[int, int]] = []
        self.last_wps: List[Tuple[int, int]] = []
        self.wp_progress_idx: int = 0
        self.last_plan_t: float = 0.0
        self._preview_persist_ver: int = -1
        self._lock = threading.Lock()

    def clear_routes(self) -> None:
        """清空当前规划路线与预览路线（复位/回到 WAIT 时调用）。"""
        with self._lock:
            self.active_req_id = 0
            self.active_wps = []
            self.last_wps = []
            self.wp_progress_idx = 0
            self._preview_persist_ver = -1
            self._prev_map_locked = False
            self._start_snapshot_due_t = None
            self._start_snapshot_taken = False

    def schedule_start_snapshot(self, delay_sec: float = 0.5, now: Optional[float] = None) -> None:
        """发车后延迟 delay_sec 拍摄第一次持久障碍快照（避开按开关站在车前的人）。"""
        t = time.monotonic() if now is None else now
        with self._lock:
            if not self._start_snapshot_taken and self._start_snapshot_due_t is None and not self.map_locked:
                self._start_snapshot_due_t = t + max(0.0, float(delay_sec))

    def maybe_take_snapshots(self, now: Optional[float] = None) -> int:
        """到达发车后 0.5s 时机时把活图确认障碍并入持久层（返回新增格数）。"""
        t = time.monotonic() if now is None else now
        with self._lock:
            due = self._start_snapshot_due_t
            taken = self._start_snapshot_taken
            locked = self.map_locked
            if taken or due is None or t < due:
                return 0
            self._start_snapshot_taken = True
            self._start_snapshot_due_t = None
            if locked:
                return 0
        added = self.planner.snapshot_persistent()
        print(f"[field_lidar] 快照①(发车+0.5s) 并入持久障碍 +{added} 格，合计 {len(self.planner.persistent_cells())} 格", flush=True)
        return added

    def _advance_wp_progress(self, pose_xy: Tuple[float, float],
                             wps: List[Tuple[int, int]]) -> None:
        """单调推进已走过的拐点下标，避免网页轨迹把当前车位连回已通过的旧拐点产生斜线。"""
        if len(wps) <= 1:
            return
        cx, cy = pose_xy
        while self.wp_progress_idx < len(wps) - 1:
            ax, ay = wps[self.wp_progress_idx]
            bx, by = wps[self.wp_progress_idx + 1]
            if math.hypot(cx - ax, cy - ay) <= 80.0:
                self.wp_progress_idx += 1
                continue
            vx, vy = float(bx - ax), float(by - ay)
            seg_len2 = vx * vx + vy * vy
            if seg_len2 <= 1.0:
                self.wp_progress_idx += 1
                continue
            seg_len = math.sqrt(seg_len2)
            proj = ((cx - ax) * vx + (cy - ay) * vy) / seg_len
            perp = abs((cx - ax) * vy - (cy - ay) * vx) / seg_len
            if 40.0 <= proj <= seg_len + 80.0 and perp <= 180.0:
                self.wp_progress_idx += 1
                continue
            break

    def handle_pose_goal(self, msg: dict, now: Optional[float] = None) -> List[dict]:
        """纯逻辑处理一条 0x50 JSON，返回待发 0x51 JSON：
        - 建图期（nav_active=0, locked=0）：图更新时并行刷新预览路线（供 8767 查看，不打断单片机）；
        - 锁图行车期（nav_active=1, locked=1）：仅在新请求或原地无路可走时规划，行驶途中绝不因
          blocked_now 重规划/发 STOP_REPLAN 打断底盘。
        """
        t = time.monotonic() if now is None else now
        flags = int(msg.get("nav_active", 0))
        nav_active = bool(flags & NAV_FLAG_ACTIVE)
        locked = bool(flags & NAV_FLAG_MAP_LOCKED) if self.honor_map_lock else False

        snap_due_now = False
        snap_lock_now = False
        with self._lock:
            self.latest_pose = msg
            self.last_pose_wall_t = time.time()
            self.map_locked = locked
            if "run_state" in msg:
                cur_rs = int(msg["run_state"])
                self.run_active = (cur_rs == 1)
                if cur_rs == 0:
                    self._start_snapshot_due_t = None
                    self._start_snapshot_taken = False
                elif cur_rs == 1 and self._prev_run_state in (None, 0):
                    if not locked and not self._start_snapshot_taken and self._start_snapshot_due_t is None:
                        self._start_snapshot_due_t = t + 0.5
                self._prev_run_state = cur_rs
            if (not self._start_snapshot_taken) and self._start_snapshot_due_t is not None and t >= self._start_snapshot_due_t:
                self._start_snapshot_taken = True
                self._start_snapshot_due_t = None
                if not locked:
                    snap_due_now = True
            if (not self._prev_map_locked) and locked:
                snap_lock_now = True
            self._prev_map_locked = locked

        if snap_due_now:
            added1 = self.planner.snapshot_persistent()
            print(f"[field_lidar] 快照①(发车+0.5s) 并入持久障碍 +{added1} 格，合计 {len(self.planner.persistent_cells())} 格", flush=True)
        if snap_lock_now:
            added2 = self.planner.snapshot_persistent()
            print(f"[field_lidar] 快照②(补扫锁图) 并入持久障碍 +{added2} 格，合计 {len(self.planner.persistent_cells())} 格", flush=True)

        with self._lock:
            if not nav_active:
                self.active_req_id = 0
                self.active_wps = []
                self.wp_progress_idx = 0
                # 发车前等待与出区补扫期，建图与规划并行（刷新预览路线，不向 MCU 下发执行）
                if not locked:
                    cur_ver = self.planner.persistent_version()
                    if cur_ver != self._preview_persist_ver or not self.last_wps:
                        pose_xy = (float(msg["x_mm"]), float(msg["y_mm"]))
                        gx, gy = float(msg.get("goal_x_mm", 0)), float(msg.get("goal_y_mm", 0))
                        goal_xy = (gx, gy) if (gx > 0 or gy > 0) else (1200.0, 2013.0)
                        preview = self.planner.plan(pose_xy, goal_xy, now=t, ignore_dynamic=False)
                        if preview is not None:
                            self.last_wps = list(preview)
                            self.wp_progress_idx = 0
                        self._preview_persist_ver = cur_ver
                return []

            req_id = int(msg["req_id"]) & 0xFF
            pose_xy = (float(msg["x_mm"]), float(msg["y_mm"]))
            goal_xy = (float(msg["goal_x_mm"]), float(msg["goal_y_mm"]))
            out: List[dict] = []

            new_req = (req_id != self.active_req_id)
            # 图锁定后（赛中行车段）彻底关闭途中 blocked_now 复查与 STOP_REPLAN，
            # 沿下发路线一次执行到底，绝不因里程计微漂中途停车。
            blocked_now = (not locked and not new_req and bool(self.active_wps)
                           and not self.planner.polyline_is_clear(
                               pose_xy, self.active_wps, now=t, ignore_dynamic=False))

            if new_req or blocked_now or (not self.active_wps and (t - self.last_plan_t) >= self.replan_cooldown_sec):
                if blocked_now:
                    self.plan_seq = (self.plan_seq + 1) & 0xFF or 1
                    self.last_status = WP_STATUS_STOP_REPLAN
                    out.append({
                        "req_id": req_id,
                        "plan_seq": self.plan_seq,
                        "status": WP_STATUS_STOP_REPLAN,
                        "waypoints": [],
                    })
                wps = self.planner.plan(pose_xy, goal_xy, now=t, ignore_dynamic=locked)
                self.active_req_id = req_id
                self.last_plan_t = t
                self.plan_seq = (self.plan_seq + 1) & 0xFF or 1
                if wps is None:
                    self.active_wps = []
                    self.wp_progress_idx = 0
                    self.last_status = WP_STATUS_NO_PATH
                    out.append({
                        "req_id": req_id,
                        "plan_seq": self.plan_seq,
                        "status": WP_STATUS_NO_PATH,
                        "waypoints": [],
                    })
                else:
                    self.active_wps = wps
                    self.last_wps = list(wps)
                    self.wp_progress_idx = 0
                    self.last_status = WP_STATUS_OK
                    out.append({
                        "req_id": req_id,
                        "plan_seq": self.plan_seq,
                        "status": WP_STATUS_OK,
                        "waypoints": [[x, y] for x, y in wps],
                    })
            if self.active_wps:
                self._advance_wp_progress(pose_xy, self.active_wps)
            return out

    def build_viewer_state(self, now: Optional[float] = None,
                           point_stride: int = 2) -> dict:
        pts_m, full_m, scan_seq, scan_t = self.planner.get_latest_scan_m()
        stride = max(1, int(point_stride))
        if stride > 1:
            pts_m = pts_m[::stride]
            full_m = full_m[::stride]
        persist_cells = self.planner.persistent_cells()
        dyn_cells = [] if self.map_locked else self.planner.dynamic_cells(now=now)
        scan_hz, scan_age_s = self.planner.get_scan_health(now_mono=now)
        with self._lock:
            p = dict(self.latest_pose) if self.latest_pose is not None else None
            pose_wall_t = self.last_pose_wall_t
            wps = list(self.active_wps) if self.active_wps else list(self.last_wps)
            if wps:
                wps = wps[min(self.wp_progress_idx, len(wps) - 1):]
            flags = int(p.get("nav_active", 0)) if p else 0
            nav_active = 1 if (flags & NAV_FLAG_ACTIVE) else 0
            map_locked = self.map_locked
            lidar_status = self.lidar_status
            req_id = int(p.get("req_id", 0)) if p else 0
            plan_seq = self.plan_seq
            plan_status = self.last_status

        if p is not None:
            car_x_m = round(p["x_mm"] * 0.001, 3)
            car_y_m = round(p["y_mm"] * 0.001, 3)
            car_yaw_deg = round(p["yaw_cdeg"] * 0.01, 2)
            goal_m = [round(p["goal_x_mm"] * 0.001, 3), round(p["goal_y_mm"] * 0.001, 3)]
            pose_live = True
        else:
            car_x_m = round(DEFAULT_START_POSE_NORTH[0] * 0.001, 3)
            car_y_m = round(DEFAULT_START_POSE_NORTH[1] * 0.001, 3)
            car_yaw_deg = round(DEFAULT_START_POSE_NORTH[2] * 0.01, 2)
            goal_m = None
            pose_live = False

        route_m: List[List[float]] = []
        if wps:
            route_m.append([car_x_m, car_y_m])
            for wx, wy in wps:
                route_m.append([round(wx * 0.001, 3), round(wy * 0.001, 3)])

        return {
            "t": round(time.time(), 3),
            "seq": scan_seq,
            "scan_t": round(scan_t, 3),
            "scan_hz": scan_hz,
            "scan_age_s": scan_age_s,
            "lidar_status": lidar_status,
            "pose_live": pose_live,
            "pose_t": round(pose_wall_t, 3),
            "car": [car_x_m, car_y_m],
            "car_yaw_deg": car_yaw_deg,
            "goal": goal_m,
            "nav_active": nav_active,
            "map_locked": map_locked,
            "req_id": req_id,
            "plan_seq": plan_seq,
            "plan_status": plan_status,
            "route": route_m,
            "waypoints_mm": [[x, y] for x, y in wps],
            "cell_mm": CELL_MM,
            "persist_cells": persist_cells,
            "dyn_cells": dyn_cells,
            "points": pts_m,
            "full": full_m,
        }

    def export_viewer_state_file(self, path: str, now: Optional[float] = None,
                                 point_stride: int = 2) -> None:
        if not path:
            return
        state = self.build_viewer_state(now=now, point_stride=point_stride)
        tmp = f"{path}.tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(state, f, separators=(",", ":"))
        os.replace(tmp, path)


def _start_ros2_scan_thread(daemon: FieldNavDaemon, topic: str) -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    class _ScanSub(Node):
        def __init__(self):
            super().__init__("field_lidar_planner")
            self.create_subscription(LaserScan, topic, self._on_scan, qos_profile_sensor_data)

        def _on_scan(self, msg: LaserScan):
            p = daemon.latest_pose
            if p is None:
                px, py, pyaw = (DEFAULT_START_POSE_NORTH[0], DEFAULT_START_POSE_NORTH[1],
                                DEFAULT_START_POSE_NORTH[2] / 100.0)
            else:
                px, py, pyaw = p["x_mm"], p["y_mm"], p["yaw_cdeg"] / 100.0
            daemon.planner.ingest_scan(
                px, py, pyaw,
                msg.ranges, msg.angle_min, msg.angle_increment,
                map_locked=False,
                snapshot_only=True,
            )

    def _run():
        rclpy.init()
        node = _ScanSub()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
            rclpy.shutdown()

    th = threading.Thread(target=_run, daemon=True)
    th.start()


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="A_FIELD_LIGHT 轻量化 3 步直连避障规划器")
    p.add_argument("--listen-port", type=int, default=19550, help="接收 vision_main 0x50 的本机 UDP 端口")
    p.add_argument("--reply-port", type=int, default=19551, help="回发 0x51 给 vision_main 的本机 UDP 端口")
    p.add_argument("--scan-topic", default="/scan", help="ROS2 激光雷达话题")
    p.add_argument("--robot-radius-mm", type=int, default=150, help="车体安全膨胀半径 mm")
    p.add_argument("--lidar-yaw-offset", type=float, default=90.0, help="雷达相对车头安装偏角 deg（本车实测 90）")
    p.add_argument("--lidar-offset-x", type=float, default=0.0, help="雷达相对车心前向(+X车头)安装偏移 mm")
    p.add_argument("--lidar-offset-y", type=float, default=0.0, help="雷达相对车心左侧(+Y车左)安装偏移 mm")
    p.add_argument("--confirm-hits", type=int, default=3, help="同一 25mm 格命中几帧扫描即永久记住障碍")
    p.add_argument("--no-map-lock", action="store_true", help="禁用补扫后锁图（允许行进中继续新增障碍，默认锁图）")
    p.add_argument("--map-file", default="/tmp/field_obstacles.json", help="持久障碍落盘文件（空串禁用）")
    p.add_argument("--clear-map", action="store_true", help="启动时清空上次落盘的持久障碍")
    p.add_argument("--state-file", default="/tmp/field_nav_state.json", help="供 8767 实时 viewer 读取的状态快照路径")
    p.add_argument("--state-export-hz", type=float, default=5.0, help="导出 viewer 状态快照频率 Hz（默认 5Hz，减轻 Jetson 负载）")
    p.add_argument("--viewer-point-stride", type=int, default=2, help="viewer 点云抽稀步长（默认 2，仅影响网页显示，不影响内部 A* 建图）")
    p.add_argument("--clear-flag-file", default="/tmp/field_nav_clear.flag", help="viewer 清障信号文件路径")
    p.add_argument("--obs-margin-mm", type=int, default=100,
                   help="雷达扫描障碍额外外扩误差余量 mm（静态黄岛保持 robot_radius；一档无路自动退回二档）")
    p.add_argument("--lidar-watchdog-cmd", default="", help="U2: 雷达静默超时自动重启命令（空串关闭自动重启）")
    p.add_argument("--lidar-silence-sec", type=float, default=5.0, help="U2: /scan 静默判定秒数")
    p.add_argument("--no-ros", action="store_true", help="离线调试：不连 ROS2，只用静态岛+模拟障碍")
    p.add_argument("--sim-obs", action="append", default=[],
                   help="模拟圆障碍 x_mm,y_mm,r_mm（可多次传入，供离线联调，写入持久层）")
    return p.parse_args()


def main() -> int:
    args = parse_args()
    planner = FieldGridPlanner(
        robot_radius_mm=args.robot_radius_mm,
        obs_margin_mm=args.obs_margin_mm,
        lidar_yaw_offset_deg=args.lidar_yaw_offset,
        lidar_offset_x_mm=args.lidar_offset_x,
        lidar_offset_y_mm=args.lidar_offset_y,
        confirm_hits=args.confirm_hits,
    )
    if args.map_file:
        if args.clear_map and os.path.exists(args.map_file):
            try:
                os.remove(args.map_file)
            except OSError:
                pass
            print(f"[field_lidar] 已清空持久障碍文件 {args.map_file}")
        else:
            n_loaded = planner.load_persistent_map(args.map_file)
            if n_loaded:
                print(f"[field_lidar] 已恢复持久障碍 {n_loaded} 格 ({args.map_file})")

    daemon = FieldNavDaemon(
        planner,
        listen_addr=("127.0.0.1", args.listen_port),
        reply_addr=("127.0.0.1", args.reply_port),
        honor_map_lock=not args.no_map_lock,
    )

    sim_obs = []
    for spec in args.sim_obs:
        parts = [float(v) for v in spec.split(",")]
        if len(parts) == 3:
            sim_obs.append(tuple(parts))
            planner.mark_circle_obstacle(parts[0], parts[1], parts[2], persistent=True)

    ros_ok = False
    if not args.no_ros:
        try:
            _start_ros2_scan_thread(daemon, args.scan_topic)
            ros_ok = True
            daemon.lidar_status = "waiting"
            print(f"[field_lidar] ROS2 订阅 {args.scan_topic} 已启动 (yaw_off={args.lidar_yaw_offset}deg)")
        except Exception as e:
            daemon.lidar_status = "offline"
            print(f"[field_lidar] 警告: ROS2 启动失败，退化为静态图模式: {e}")
    else:
        daemon.lidar_status = "sim"

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(daemon.listen_addr)
    sock.settimeout(0.1)
    print(f"[field_lidar] UDP 监听 {daemon.listen_addr} -> 回发 {daemon.reply_addr} "
          f"(radius={args.robot_radius_mm}mm, confirm={args.confirm_hits}, lock={not args.no_map_lock})")

    last_export_t = 0.0
    last_saved_ver = planner.persistent_version()
    last_save_t = 0.0
    start_mono = time.monotonic()
    last_wd_restart_t = 0.0
    wd_running = False

    def _run_watchdog_cmd(cmd: str) -> None:
        nonlocal wd_running
        try:
            print(f"[field_lidar][U2] /scan 静默超时，自动执行雷达重启: {cmd}", flush=True)
            subprocess.run(cmd, shell=True, timeout=20, check=False)
        except Exception as exc:
            print(f"[field_lidar][U2] 雷达重启命令异常: {exc}", flush=True)
        finally:
            wd_running = False

    try:
        while True:
            now_m = time.monotonic()
            for ox, oy, r in sim_obs:
                planner.mark_circle_obstacle(ox, oy, r, now=now_m, persistent=True)

            # 雷达健康监测 + 可选静默自动自愈
            if ros_ok:
                hz, age = planner.get_scan_health(now_mono=now_m)
                if wd_running:
                    daemon.lidar_status = "restarting"
                elif age >= 0.0 and age <= args.lidar_silence_sec and hz > 0.5:
                    daemon.lidar_status = "ok"
                else:
                    silent_for = age if age >= 0.0 else (now_m - start_mono)
                    daemon.lidar_status = "stale" if silent_for > args.lidar_silence_sec else "waiting"
                    if (args.lidar_watchdog_cmd
                            and silent_for > args.lidar_silence_sec
                            and (now_m - last_wd_restart_t) >= 25.0):
                        last_wd_restart_t = now_m
                        wd_running = True
                        daemon.lidar_status = "restarting"
                        threading.Thread(
                            target=_run_watchdog_cmd, args=(args.lidar_watchdog_cmd,), daemon=True
                        ).start()

            if args.clear_flag_file and os.path.exists(args.clear_flag_file):
                try:
                    os.remove(args.clear_flag_file)
                except OSError:
                    pass
                planner.clear_persistent_obstacles()
                if args.map_file:
                    try:
                        planner.save_persistent_map(args.map_file)
                    except OSError:
                        pass
                last_saved_ver = planner.persistent_version()
                print("[field_lidar] 收到清障请求，已清空全部持久障碍")

            export_period = 1.0 / max(0.5, float(args.state_export_hz))
            if args.state_file and (now_m - last_export_t) >= export_period:
                try:
                    daemon.export_viewer_state_file(
                        args.state_file, now=now_m, point_stride=args.viewer_point_stride
                    )
                except OSError:
                    pass
                last_export_t = now_m

            cur_ver = planner.persistent_version()
            if args.map_file and cur_ver != last_saved_ver and (now_m - last_save_t) >= 1.0:
                try:
                    planner.save_persistent_map(args.map_file)
                    last_saved_ver = cur_ver
                    last_save_t = now_m
                except OSError:
                    pass

            try:
                raw, _ = sock.recvfrom(4096)
            except socket.timeout:
                continue
            try:
                msg = json.loads(raw.decode("utf-8"))
            except Exception:
                continue
            replies = daemon.handle_pose_goal(msg)
            for rep in replies:
                sock.sendto(json.dumps(rep).encode("utf-8"), daemon.reply_addr)
                print(f"[field_lidar] tx req={rep['req_id']} seq={rep['plan_seq']} "
                      f"st={rep['status']} wp={len(rep['waypoints'])}")
    except KeyboardInterrupt:
        return 0
    finally:
        sock.close()


if __name__ == "__main__":
    raise SystemExit(main())
