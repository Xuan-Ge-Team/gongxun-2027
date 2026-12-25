"""环内数字识别（今年圆环中心标 1/2/3，官方规则表3/图4）：精确环位置身份。

参考西安理工 ring_station_detector 的位置定身份思路，但今年环内有数字，直接读数字
比按 x 排序更准（不依赖 ring1_side 标定、不怕朝向/缺环）。数字为固定印刷字体，
用实拍模板归一后 IoU 匹配；置信度不足返回 0 交由调用侧回退位置身份。
模板目录：config/ring_digit_templates/（由实拍圆环图像提取）。
"""
import cv2
import numpy as np
from pathlib import Path

_TEMPLATES = None
_NAME = {1: "one", 2: "two", 3: "three"}


def _load():
    global _TEMPLATES
    if _TEMPLATES is None:
        d = Path(__file__).resolve().parent / "config" / "ring_digit_templates"
        _TEMPLATES = {}
        for n in (1, 2, 3):
            p = d / f"digit_{n}.png"
            if p.is_file():
                t = cv2.imread(str(p), cv2.IMREAD_GRAYSCALE)
                if t is not None:
                    t = np.squeeze(t)          # 防单通道 PNG 读成 (H,W,1)，保证 2D 与 nb 同形
                    if t.ndim == 2:
                        _TEMPLATES[n] = (t > 128).astype(np.uint8)
    return _TEMPLATES


def recognize_digit(gray, cx, cy, radius):
    """环中心区域读数字。返回 (digit1..3, score)；不可信返回 (0, score)。"""
    tpl = _load()
    if not tpl:
        return 0, 0.0
    h, w = gray.shape
    r = int(max(8, radius * 0.5))          # 数字区≈环半径一半，排除同心环圈
    x0, x1 = max(0, int(cx - r)), min(w, int(cx + r))
    y0, y1 = max(0, int(cy - r)), min(h, int(cy + r))
    roi = gray[y0:y1, x0:x1]
    if roi.size == 0:
        return 0, 0.0
    _, bw = cv2.threshold(roi, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    # 连通域取最大面积块=数字（同心环圈弧细、面积小，被排除），避免方角扫到环圈。
    n, lab, stats, _cent = cv2.connectedComponentsWithStats(bw, 8)
    if n <= 1:
        return 0, 0.0
    k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    x, y, ww, hh, area = stats[k]
    if area < 20:
        return 0, 0.0
    digit = ((lab[y:y + hh, x:x + ww] == k) * 255).astype(np.uint8)
    best_d, best_s = 0, 0.0
    for k_rot in range(4):
        norm = cv2.resize(np.rot90(digit, k_rot), (32, 40), interpolation=cv2.INTER_NEAREST)
        nb = (norm > 128).astype(np.uint8)
        for n, t in tpl.items():
            union = np.logical_or(nb, t).sum()
            s = float(np.logical_and(nb, t).sum()) / union if union else 0.0
            if s > best_s:
                best_s, best_d = s, n
    if best_s < 0.5:
        return 0, best_s
    return best_d, best_s


def digit_name(digit):
    return _NAME.get(digit)
