#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""field_ui.py — A_FIELD_LIGHT 极简无锁触屏界面（配合 field_brain.py）

特点：
  - 全程带 LRU 缓存字体，零内存泄漏；
  - 大字显示任务码（满足 ≥12mm 赛题可视要求）+ 抓取/放置计数 + 系统状态条；
  - 单手势发车按钮（按住不动满 0.8s → 北侧起点，向上滑约 1.5cm → 南侧起点，介于两者之间不识别，轻点忽略）；
  - 直接写 /tmp/field_start_cmd.json 给 field_brain.py 发 0x04，没有任何会话/回执/F6 锁死！
"""
import argparse
import functools
import json
import math
import os
import time

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

STATE_FILE_DEFAULT = "/tmp/field_ui_state.json"
START_CMD_FILE_DEFAULT = "/tmp/field_start_cmd.json"
WINDOW_NAME = "C2027_FIELD_UI"
LONG_PRESS_SEC = 0.8
# 北侧按住判定允许的手指抖动半径：40px ≈ 5 毫米（1px≈0.136mm），按住期间离按下点须一直小于该值
HOLD_JITTER_PX = 40
# 南侧上滑判定阈值：从按下点算起滑动 110px ≈ 1.5 厘米，达到即立刻发南侧
SWIPE_PX = 110
# 5寸 800x480 屏（1px≈0.1359mm）：规则要求任务码与计数实际字形墨高 ≥12mm ⇒ ≥89px。
# 122pt 字号实测数字墨高 ≈94px（≥89px，约 13mm）。
TASKCODE_MIN_H_PX = 89
TASKCODE_SIZE_CAP = 122
COUNTER_LABEL_SIZE = 112

# 状态文件超时/读取失败时保留最后一次非空任务码与非零计数，只把在线/就绪状态置为离线
_LAST_GOOD = {"task_code": "", "grasp": 0, "place": 0}

_FONT_PATHS = (
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
    "C:/Windows/Fonts/msyhbd.ttc",
    "C:/Windows/Fonts/msyh.ttc",
    "C:/Windows/Fonts/simhei.ttf",
)


@functools.lru_cache(maxsize=24)
def get_font(size: int):
    for p in _FONT_PATHS:
        if os.path.exists(p):
            try:
                return ImageFont.truetype(p, size)
            except Exception:
                continue
    return ImageFont.load_default()


def button_rect(w: int = 800, h: int = 480):
    return (160, h - 84, w - 160, h - 18)


def taskcode_glyph_height_px(size: int = TASKCODE_SIZE_CAP) -> int:
    """返回任务码数字 '8' 的实际字形墨高(px)，用于复核 ≥12mm(89px) 规则线。"""
    f = get_font(size)
    bbox = f.getbbox("8")
    return int(bbox[3] - bbox[1]) if bbox else 0


def classify_gesture(held_sec: float, dist_px: float, already_fired: bool) -> str:
    """单手势判定纯函数（不依赖界面状态）。

    dist_px = 本次按压期间手指离按下点的最远距离，由调用方累计传入，
              以体现“按住期间距离一直小于 HOLD_JITTER_PX”这一条件；
    already_fired = 本次按压是否已判定（已发车或已进入不识别），为真时恒返回 none。
    返回：north=按住不动满时长（北侧）/ south=滑动达阈值（南侧）/
          ambiguous=按满时长但位移介于抖动与滑动阈值之间（没识别）/ none=继续观察。
    """
    if already_fired:
        return "none"
    if dist_px >= SWIPE_PX:
        return "south"
    if held_sec < LONG_PRESS_SEC:
        return "none"
    return "north" if dist_px < HOLD_JITTER_PX else "ambiguous"


def read_ui_state(path: str) -> dict:
    try:
        with open(path, "r", encoding="utf-8") as f:
            st = json.load(f)
        if time.time() - float(st.get("ts", 0.0)) <= 2.5:
            tc = (st.get("task_code") or "").strip()
            grasp = int(st.get("grasp", 0) or 0)
            place = int(st.get("place", 0) or 0)
            if tc or (grasp == 0 and place == 0):
                _LAST_GOOD.update(task_code=tc, grasp=grasp, place=place)
            else:
                st["task_code"] = _LAST_GOOD["task_code"]
            return st
    except Exception:
        pass
    return {
        "mcu_online": False, "ready_for_start": False, "run_state": "OFFLINE",
        "step_idx": 0, "vision_mode": "idle", "task_code": _LAST_GOOD["task_code"],
        "grasp": _LAST_GOOD["grasp"], "place": _LAST_GOOD["place"],
        "cam_ok": False, "lidar_hz": 0.0,
        "lidar_status": "offline", "map_locked": False, "persist_obs": 0,
        "mem_pct": 0,
    }


def write_start_cmd(path: str, side: int) -> bool:
    try:
        tmp = f"{path}.tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump({"side": int(side), "ts": round(time.time(), 3)}, f)
        os.replace(tmp, path)
        return True
    except OSError:
        return False


def _draw_center(d: ImageDraw.ImageDraw, text: str, y: int, font, fill, w: int):
    tw = d.textlength(text, font=font)
    d.text(((w - tw) * 0.5, y), text, font=font, fill=fill)


def render_frame(st: dict, gesture: dict, toast: str, toast_color, now: float,
                 fired_side: int = 0, w: int = 800, h: int = 480):
    img = Image.new("RGB", (w, h), (16, 19, 24))
    d = ImageDraw.Draw(img)

    # 1. 顶部任务码区（122pt 8+7 双行保留全部15字符，按真实墨迹上沿定位）
    tc = (st.get("task_code") or "").strip()
    if tc:
        parts = (tc,) if len(tc) <= 10 else (tc[:8], tc[8:])
        size = TASKCODE_SIZE_CAP
        while size > 56:
            f_tc = get_font(size)
            if all(d.textlength(part, font=f_tc) <= (w - 40) for part in parts):
                break
            size -= 4
        y_tc = 8
        colors = ((255, 235, 110), (130, 235, 255))
        for idx, part in enumerate(parts):
            box = d.textbbox((0, 0), part, font=f_tc)
            ink_h = box[3] - box[1]
            _draw_center(d, part, y_tc - box[1], f_tc, colors[idx % 2], w)
            y_tc += ink_h + 16
    else:
        _draw_center(d, "--- + ---", 26, get_font(96), (110, 118, 130), w)
        _draw_center(d, "等待扫码", 148, get_font(34), (130, 140, 155), w)

    d.line([(24, 230), (w - 24, 230)], fill=(55, 65, 80), width=2)

    # 2. 中部双计数（数字同 122pt 保证墨高 ≥12mm，横排居中不触碰下方状态条）
    f_lbl = get_font(COUNTER_LABEL_SIZE)
    f_cnt = get_font(TASKCODE_SIZE_CAP)
    for cx, label, val, color in ((w * 0.25, "抓取", st.get("grasp", 0), (110, 240, 150)),
                                  (w * 0.75, "放置", st.get("place", 0), (110, 210, 255))):
        ns = str(val)
        lw = d.textlength(label, font=f_lbl)
        nw = d.textlength(ns, font=f_cnt)
        left = cx - (lw + 14 + nw) * 0.5
        for x, text, font, fill in ((left, label, f_lbl, (195, 205, 220)),
                                    (left + lw + 14, ns, f_cnt, color)):
            box = d.textbbox((0, 0), text, font=font)
            ink_h = box[3] - box[1]
            d.text((x, 238 + (98 - ink_h) * 0.5 - box[1]), text, font=font, fill=fill)

    mcu_txt = "MCU在线" if st.get("mcu_online") else "MCU离线"
    cam_txt = "相机OK" if st.get("cam_ok") else "相机离线"
    lid_st = st.get("lidar_status", "offline")
    lid_hz = float(st.get("lidar_hz", 0.0) or 0.0)
    lidar_bad = lid_st in ("usb_replug", "stale", "offline") or (
        lid_hz <= 0.5 and lid_st not in ("waiting", "sim", "restarting")
    )
    if lid_st == "usb_replug":
        lid_txt = "需重插雷达USB"
    elif lid_st in ("stale", "offline"):
        lid_txt = f"雷达断流({lid_hz:.0f}Hz)"
    elif lid_st == "restarting":
        lid_txt = "雷达重启中"
    else:
        lid_txt = f"雷达{lid_hz:.0f}Hz"
    mem_txt = f"内存{st.get('mem_pct', 0)}%" if st.get("mem_pct") else "内存--"
    run_txt = f"{st.get('run_state', '?')} S{st.get('step_idx', 0)} [{st.get('vision_mode', 'idle')}]"
    bar_color = (255, 75, 75) if (not st.get("mcu_online") or lidar_bad) else (120, 225, 150)
    _draw_center(d, f"{mcu_txt} | {cam_txt} | {lid_txt} | {mem_txt} | {run_txt}",
                 342, get_font(20), bar_color, w)

    # 3. 底部发车按钮 + 手势/告警提示（留 18px 下边距防 5" 屏 overscan 裁边）
    x0, y0, x1, y1 = button_rect(w, h)
    ready = bool(st.get("ready_for_start"))
    fail_cnt = int(st.get("place_fail_cnt", 0) or 0)
    fail_last = int(st.get("place_fail_last", 0) or 0)
    if gesture.get("down"):
        if gesture.get("ambiguous"):
            # 按满时长但位移介于抖动与滑动阈值之间：不识别，松手前不再发车
            hint = "没识别，请松手重按"
            btn_bg = (150, 90, 170)
        elif gesture.get("fired_side_in_press"):
            # 手指未松且发车指令真写成功：明确告知已发车，避免误以为还没发
            hint = f"已发送 {'北侧' if gesture['fired_side_in_press'] == 1 else '南侧'}发车指令！"
            btn_bg = (30, 150, 80)
        elif gesture.get("press_note"):
            # 识别了手势但没发出去：按住期间原样显示原因
            hint = gesture["press_note"]
            btn_bg = (65, 72, 82)
        else:
            held = now - gesture["t0"]
            hint = f"按住中 {held:.1f}s / {LONG_PRESS_SEC:.1f}s（按住不动=北侧，向上滑=南侧）"
            btn_bg = (30, 150, 80) if held >= LONG_PRESS_SEC else (180, 130, 30)
        _draw_center(d, hint, y0 - 28, get_font(20), (255, 225, 120), w)
    else:
        btn_bg = (32, 135, 72) if ready else (65, 72, 82)
        if toast:
            _draw_center(d, toast, y0 - 28, get_font(20), toast_color, w)
        elif fail_cnt > 0:
            _draw_center(d, f"第 {fail_last} 件没放（共 {fail_cnt} 件未放）",
                         y0 - 28, get_font(22), (255, 80, 80), w)
        elif lid_st == "usb_replug":
            _draw_center(d, "雷达重启无效：需重插雷达 USB！",
                         y0 - 28, get_font(22), (255, 75, 75), w)
        elif lid_st in ("stale", "offline"):
            _draw_center(d, "警告：雷达断流 0Hz！",
                         y0 - 28, get_font(22), (255, 75, 75), w)
        elif fired_side:
            # 发车后常驻提示：由主循环在 run_state 回到 WAIT 时清掉 fired_side
            _draw_center(d, f"本次：{'北侧' if fired_side == 1 else '南侧'}发车",
                         y0 - 28, get_font(20), (120, 240, 150), w)

    d.rounded_rectangle([x0, y0, x1, y1], radius=12, fill=btn_bg, outline=(220, 230, 240), width=2)
    if ready:
        label = "启动（长按北 / 上滑南）"
    elif st.get("mcu_online") and st.get("run_state") == "WAIT":
        label = "等待 IMU 就绪..."
    else:
        label = f"状态：{st.get('run_state', 'OFFLINE')}"
    lbox = d.textbbox((0, 0), label, font=get_font(30))
    _draw_center(d, label, y0 + (y1 - y0 - (lbox[3] - lbox[1])) * 0.5 - lbox[1],
                 get_font(30), (255, 255, 255), w)

    return cv2.cvtColor(np.array(img), cv2.COLOR_RGB2BGR)


def main() -> int:
    ap = argparse.ArgumentParser(description="A_FIELD_LIGHT 极简无锁触屏 UI")
    ap.add_argument("--state", default=STATE_FILE_DEFAULT)
    ap.add_argument("--start-cmd", default=START_CMD_FILE_DEFAULT)
    ap.add_argument("--windowed", action="store_true")
    ap.add_argument("--fps", type=float, default=5.0)
    args = ap.parse_args()

    gh = taskcode_glyph_height_px()
    if gh < TASKCODE_MIN_H_PX:
        raise RuntimeError(f"任务码字形墨高不足: {gh}px < {TASKCODE_MIN_H_PX}px（字体回退或字号不合格，拒绝上场）")

    if os.name == "posix" and os.environ.get("DISPLAY"):
        try:
            import subprocess
            subprocess.run(["xset", "s", "off", "-dpms"], capture_output=True, timeout=2)
        except Exception:
            pass

    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
    if not args.windowed:
        cv2.setWindowProperty(WINDOW_NAME, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)

    # 手势状态：down=按住中；(x0,y0)/t0=按下点与时刻；max_dist=按住期间离按下点最远距离；
    # fired=本次按压已判定（已发车或已不识别）；ambiguous=没识别；
    # fired_side_in_press=真正写成功发车指令的侧别（0未发出/1北/2南，供按住中提示）；
    # press_note=本次按压没发出去的原因（空串=无，如“当前不可发车（…）/写发车指令失败”，供按住中提示）；
    # pending_side=待主循环消费（0轻点/1北/2南），只在主循环取走时清，按下时不清防止吞指令
    gesture = {"down": False, "x0": 0, "y0": 0, "t0": 0.0, "max_dist": 0.0,
               "fired": False, "ambiguous": False, "fired_side_in_press": 0,
               "press_note": "", "pending_side": -1}

    def _hit(x, y):
        x0, y0, x1, y1 = button_rect()
        return x0 <= x <= x1 and y0 <= y <= y1

    def on_mouse(event, x, y, _flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN and _hit(x, y):
            # 按下：记录按下点与时刻，清本次按压标志；pending_side 不清，
            # 防止上一次按压刚发出还没被主循环取走时被吞掉
            gesture["down"] = True
            gesture["x0"], gesture["y0"] = x, y
            gesture["t0"] = time.monotonic()
            gesture["max_dist"] = 0.0
            gesture["fired"] = False
            gesture["ambiguous"] = False
            gesture["fired_side_in_press"] = 0
            gesture["press_note"] = ""
        elif event == cv2.EVENT_MOUSEMOVE and gesture["down"] and not gesture["fired"]:
            # 发出之后到松手之前忽略一切移动事件；上滑达阈值立刻发南侧，不等松手
            dist = math.hypot(x - gesture["x0"], y - gesture["y0"])
            if dist > gesture["max_dist"]:
                gesture["max_dist"] = dist
            verdict = classify_gesture(time.monotonic() - gesture["t0"], gesture["max_dist"],
                                       gesture["fired"])
            if verdict == "south":
                gesture["fired"] = True
                gesture["pending_side"] = 2
        elif event in (cv2.EVENT_LBUTTONUP, cv2.EVENT_RBUTTONUP) and gesture["down"]:
            # 兼容 GTK2 触摸屏把松手报为 RBUTTONUP(event=4)；松手不做判定，只清状态，短按+小位移算轻点提示
            held = time.monotonic() - gesture["t0"]
            if (not gesture["fired"] and held < LONG_PRESS_SEC
                    and gesture["max_dist"] < SWIPE_PX):
                gesture["pending_side"] = 0
            gesture["down"] = False
            gesture["fired"] = False
            gesture["ambiguous"] = False
            gesture["fired_side_in_press"] = 0
            gesture["press_note"] = ""

    cv2.setMouseCallback(WINDOW_NAME, on_mouse)
    fired_side, fired_left_wait = 0, False  # 本次发车侧别（1北/2南）；“曾离开 WAIT”标记防状态刷新延迟误清
    toast, toast_color, toast_until = "", (255, 200, 90), 0.0
    wait_ms = max(20, int(1000.0 / max(1.0, args.fps)))

    try:
        while True:
            now = time.monotonic()
            st = read_ui_state(args.state)

            # 每帧手势判定：按住满时长且抖动内 → 北侧（南侧通常已在移动事件里立刻发出）
            if gesture["down"]:
                verdict = classify_gesture(now - gesture["t0"], gesture["max_dist"], gesture["fired"])
                if verdict in ("north", "south"):
                    gesture["fired"] = True
                    gesture["pending_side"] = 1 if verdict == "north" else 2
                elif verdict == "ambiguous":
                    # 没识别：松手前不再发车
                    gesture["fired"] = True
                    gesture["ambiguous"] = True

            side = gesture["pending_side"]
            gesture["pending_side"] = -1
            if side == 0:
                toast, toast_color = "轻点已忽略：按住0.8s=北侧 / 向上滑=南侧", (255, 200, 90)
                toast_until = now + 2.5
            elif side in (1, 2):
                sname = "北侧" if side == 1 else "南侧"
                if not st.get("ready_for_start"):
                    # 就绪检查不变：提示一次，本次按压不再重试；记日志便于真屏验证手势识别
                    note = f"当前不可发车（{st.get('run_state', 'OFFLINE')}）"
                    toast, toast_color = note, (255, 130, 110)
                    toast_until = now + 2.5
                    gesture["press_note"] = note  # 按住中提示与实际一致：没发就说原因
                    print(f"[field_ui] 识别到 {sname} 手势，但{note}", flush=True)
                else:
                    ok = write_start_cmd(args.start_cmd, side)
                    toast = f"已发送 {sname} 发车指令！" if ok else "写发车指令失败"
                    toast_color = (120, 240, 150) if ok else (255, 120, 120)
                    toast_until = now + 2.5
                    if ok:
                        fired_side, fired_left_wait = side, False
                        gesture["fired_side_in_press"] = side  # 真写成功才提示"已发送"
                    else:
                        gesture["press_note"] = toast  # 写失败：按住中显示原因
                    print(f"[field_ui] {toast}", flush=True)

            # 发车提示常驻：状态真正离开过 WAIT、之后又回到 WAIT（跑完一轮）才清
            if fired_side:
                if st.get("run_state") == "WAIT":
                    if fired_left_wait:
                        fired_side, fired_left_wait = 0, False
                else:
                    fired_left_wait = True

            cur_toast = toast if now < toast_until else ""
            cv2.imshow(WINDOW_NAME, render_frame(st, gesture, cur_toast, toast_color, now, fired_side))
            key = cv2.waitKey(wait_ms) & 0xFF
            if key in (27, ord("q")):
                break
    finally:
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
