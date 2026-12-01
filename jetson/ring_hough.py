"""ring_hough.py — 圆环检测（霍夫圆，初赛无模型路线）

借鉴西安理工 2025 智能物流搬运视觉（TransportCAR_OSS_1.0.py color_circle_position）
的思想：不靠颜色/不靠深度学习模型，用「CLAHE 光照增强 + 形态学梯度 + 霍夫圆」按形状
检测圆环，对光照变化鲁棒、无需训练权重，适合初赛稳定完赛。

与 YOLO 实例分割路线（ring_detect.py）产出同一 raw 格式：
    [(cx, cy, radius, conf, name), ...]
name 此处为占位（霍夫不分类）；环身份由 vision_main._ring_step 的三级逻辑统一判定
（环内数字模板 IoU > 三环 x 排序 > 最近邻跟踪），故今年环内数字仍被保留利用。

决赛若换物料/环外观，可切回 YOLO 路线（--ring-engine yolo，PC 训练后远程部署权重）。
"""

import cv2
import numpy as np

# 默认霍夫参数＝西安理工 TransportCAR_OSS_1.0.color_circle_position 原值（环为标准件同尺寸，
# 直接借用其已调参数）。按备用相机实测调整：
#   min_radius 25：杂点（台面边缘/贴纸）r≈17~21，真环 r≥32；
#   min_dist 300：环距约 420px，只压杂点不碰真邻环；
#   二值化用 Otsu 自适应（备用相机对比度/增益不同，固定阈值会致 RING/NONE 闪烁）。
DEFAULT_MIN_RADIUS = 25
DEFAULT_MAX_RADIUS = 50
DEFAULT_MIN_DIST = 300       # 两圆心最小间距（真环距≥420px，压杂点双检）
DEFAULT_PARAM2 = 0.80        # 圆度置信度阈：XAUT 原值0.95，本车视角略斜环呈轻微椭圆，
                             # 0.80 保证中环每帧在列（0.95/0.85 漏环），
                             # 配 detect_rings 圆心去重防同心双圆挤名额。
DEFAULT_CLAHE_CLIP = 5.0     # CLAHE 对比度限幅（西安理工同值，光照鲁棒）


def preprocess(frame, clahe_clip=DEFAULT_CLAHE_CLIP):
    """BGR 帧 → 霍夫圆友好的二值边缘图（西安理工预处理链原样，纯几何不依赖颜色）。

    腐蚀2次+膨胀7x7 去噪填洞 → 灰度 → CLAHE 光照均衡 → 形态学梯度(原灰度)增强环边缘 →
    高斯平滑(σ3) → 对比度放大 → 再高斯平滑(σ3) → Otsu 自适应二值化 → 高斯平滑(σ3)。
    返回 uint8 二值图。
    """
    eroded = cv2.erode(frame, None, iterations=2)
    dilated = cv2.dilate(eroded, np.ones((7, 7), np.uint8), 1)
    gray = cv2.cvtColor(dilated, cv2.COLOR_BGR2GRAY)
    clahe = cv2.createCLAHE(clipLimit=clahe_clip, tileGridSize=(8, 8))
    gray = clahe.apply(gray)  # 光照均衡后再取梯度（XAUT 原文 CLAHE 算了未用，此处真正启用）
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    grad = cv2.morphologyEx(gray, cv2.MORPH_GRADIENT, kernel)
    grad = cv2.GaussianBlur(grad, (7, 7), 3, 3)
    grad = cv2.convertScaleAbs(grad, alpha=4)
    grad = cv2.GaussianBlur(grad, (7, 7), 3, 3)
    # Otsu 按本帧直方图自适应选阈（固定阈值在相机梯度幅度漂移下
    # 时而切掉真环边缘时而放进噪点，是 RING/NONE 闪烁主因；Otsu 免重标换相机即用）。
    _, binary = cv2.threshold(grad, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    binary = cv2.GaussianBlur(binary, (9, 9), 3, 3)
    return binary


def detect_rings(frame, min_radius=DEFAULT_MIN_RADIUS, max_radius=DEFAULT_MAX_RADIUS,
                 min_dist=DEFAULT_MIN_DIST, param2=DEFAULT_PARAM2,
                 clahe_clip=DEFAULT_CLAHE_CLIP, max_rings=3):
    """检测圆环，返回 raw=[(cx, cy, radius, conf, name)]（与 YOLO 前端同格式）。

    conf 用霍夫圆度置信度（HOUGH_GRADIENT_ALT 第 4 返回值，0~1）；name 占位 ""，
    身份由上层三级逻辑判定。按置信度降序，最多 max_rings 个。无检出返回 []。
    """
    binary = preprocess(frame, clahe_clip=clahe_clip)
    circles = cv2.HoughCircles(
        binary, cv2.HOUGH_GRADIENT_ALT, dp=1.5, minDist=min_dist,
        param1=100, param2=param2, minRadius=min_radius, maxRadius=max_radius)
    if circles is None:
        return []
    raw = []
    for c in circles[0]:
        cx, cy, radius = float(c[0]), float(c[1]), float(c[2])
        # HOUGH_GRADIENT_ALT 新版返回第 4 列圆度置信度；旧版仅 3 列 ⇒ conf 置 1.0。
        conf = float(c[3]) if len(c) > 3 else 1.0
        raw.append((cx, cy, radius, conf, ""))
    raw.sort(key=lambda r: -r[3])           # 置信度降序
    # 同心圆靶标会让同一环检出内/外双圆（圆心几乎重合）。若直接截 top3，双圆会占两名额
    # 挤掉另一环（左环双圆挤掉中环会致环号/目标跨帧跳变）。按圆心去重：
    # 置信度降序贪心，仅收与已收圆心距 >= min_dist 的圆，同心双圆只留置信度最高者。
    kept = []
    for r in raw:
        if all((r[0] - k[0]) ** 2 + (r[1] - k[1]) ** 2 >= min_dist ** 2 for k in kept):
            kept.append(r)
            if len(kept) >= max_rings:
                break
    return kept