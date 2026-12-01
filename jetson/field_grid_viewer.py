#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""field_grid_viewer.py / grid_viewer.py — A_FIELD_LIGHT 实时点云 + 持久障碍 + 规划路径 viewer (HTTP 8767)

优先消费 field_lidar_planner.py 导出的实时快照 (/tmp/field_nav_state.json)：
  - P5: 车位图标与朝向箭头实时跟随 MCU 0x50 (x, y, yaw)，实时点云同步跟随车体平移旋转；
  - P6: 显示持久保存的 50mm 障碍格（橙红，不随 1.5s TTL 消失）+ 瞬时动态格，并提供"一键清空持久障碍"按钮；
  - P4: 叠加显示 A* 规划器下发给 MCU 的 0x51 拐点绿线、编号拐点与目标十字。
若 planner 未启动，自动回退到只读订阅 ROS2 /scan 兜底显示（不崩溃）。
"""
import json
import math
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

STATE_FILE = os.environ.get("FIELD_NAV_STATE_FILE", "/tmp/field_nav_state.json")
CLEAR_FLAG_FILE = os.environ.get("FIELD_NAV_CLEAR_FLAG", "/tmp/field_nav_clear.flag")
SIDE = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 1
FALLBACK_CAR = [2.238, 2.238] if SIDE == 1 else [2.238, 0.163]
FALLBACK_YAW = -90.0

# 默认场地几何（与 field_map_manifest_v1.json & field_lidar_planner.py 一致，无外部文件依赖）
ISL = [
    [0.55, 1.40, 1.00, 1.85],
    [1.40, 1.40, 1.85, 1.85],
    [0.55, 0.55, 1.00, 1.00],
    [1.40, 0.55, 1.85, 1.00],
]
WORK = [
    [0.00, 0.90, 0.25, 1.50],  # 暂存区
    [0.90, 0.00, 1.50, 0.25],  # 粗加工区
]
START = [
    [2.05, 2.05, 2.40, 2.40],  # 北启停区
    [2.05, 0.00, 2.40, 0.35],  # 南启停区
]
KNOWN = [
    ("turntable", [1.0, 2.1, 1.4, 2.4]),
    ("qrboard", [2.25, 1.1, 2.4, 1.3]),
]

# 若存在 field_map_manifest_v1.json 则自动优先采用（向后兼容）
for _cand in (
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "observer", "field_map_manifest_v1.json"),
    os.path.expanduser("~/vision/Vision_test_20261029/observer/field_map_manifest_v1.json"),
):
    if os.path.exists(_cand):
        try:
            _m = json.load(open(_cand, encoding="utf-8"))
            ISL = [z["rect_sw_m"] for z in _m["islands_forbidden"]]
            WORK = [_m["staging_zone"]["rect_sw_m"], _m["rough_zone"]["rect_sw_m"]]
            START = [z["rect_sw_m"] for z in _m["start_zones"]]
            break
        except Exception:
            pass

FALLBACK_STATE = {"points": [], "full": [], "seq": 0, "t": 0.0}
FALLBACK_LOCK = threading.Lock()
_API_CACHE = {"t": 0.0, "body": b"{}"}
_API_CACHE_LOCK = threading.Lock()
_API_CACHE_TTL_SEC = 0.25


def _read_sys_health():
    """读取 Linux /proc/meminfo 与 /proc/loadavg（纯标准库，<0.1ms，无额外依赖）。"""
    info = {"mem_used_mb": 0, "mem_total_mb": 0, "mem_pct": 0, "load1": 0.0}
    try:
        mem_total_kb = 0
        mem_avail_kb = 0
        with open("/proc/meminfo", "r", encoding="utf-8") as f:
            for line in f:
                if line.startswith("MemTotal:"):
                    mem_total_kb = int(line.split()[1])
                elif line.startswith("MemAvailable:"):
                    mem_avail_kb = int(line.split()[1])
                if mem_total_kb and mem_avail_kb:
                    break
        if mem_total_kb > 0:
            used_kb = max(0, mem_total_kb - mem_avail_kb)
            info["mem_total_mb"] = mem_total_kb // 1024
            info["mem_used_mb"] = used_kb // 1024
            info["mem_pct"] = int(round(100.0 * used_kb / mem_total_kb))
    except OSError:
        pass
    try:
        with open("/proc/loadavg", "r", encoding="utf-8") as f:
            info["load1"] = round(float(f.read().split()[0]), 2)
    except (OSError, ValueError, IndexError):
        pass
    return info


def _try_start_fallback_ros_sub():
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan as RosScan
    except Exception:
        return

    class _Sub(Node):
        def __init__(self):
            super().__init__("grid_viewer_fallback")
            self.create_subscription(RosScan, "/scan", self.cb, qos_profile_sensor_data)

        def cb(self, m):
            pts, full = [], []
            a = m.angle_min
            for r in m.ranges:
                if 0.20 < r < 16.0:
                    fx = FALLBACK_CAR[0] + r * math.cos(a)
                    fy = FALLBACK_CAR[1] + r * math.sin(a)
                    full.append([round(fx, 3), round(fy, 3)])
                    if 0.0 <= fx < 2.4 and 0.0 <= fy < 2.4:
                        pts.append([round(fx, 3), round(fy, 3)])
                a += m.angle_increment
            with FALLBACK_LOCK:
                FALLBACK_STATE["points"] = pts
                FALLBACK_STATE["full"] = full
                FALLBACK_STATE["seq"] += 1
                FALLBACK_STATE["t"] = time.time()

    def _run():
        try:
            rclpy.init()
            node = _Sub()
            rclpy.spin(node)
        except Exception:
            pass

    threading.Thread(target=_run, daemon=True).start()


def _read_planner_state():
    if not STATE_FILE or not os.path.exists(STATE_FILE):
        return None
    try:
        with open(STATE_FILE, "r", encoding="utf-8") as f:
            data = json.load(f)
        age = time.time() - float(data.get("t", 0.0))
        if age <= 3.0:
            data["source"] = "planner"
            data["state_age_s"] = round(age, 2)
            return data
    except Exception:
        pass
    return None


def build_api_payload():
    st = _read_planner_state()
    if st is None:
        with FALLBACK_LOCK:
            fb = dict(FALLBACK_STATE)
        st = {
            "source": "fallback_scan",
            "state_age_s": -1,
            "t": fb["t"],
            "seq": fb["seq"],
            "pose_live": False,
            "car": list(FALLBACK_CAR),
            "car_yaw_deg": FALLBACK_YAW,
            "goal": None,
            "nav_active": 0,
            "req_id": 0,
            "plan_seq": 0,
            "plan_status": 0,
            "route": [],
            "waypoints_mm": [],
            "cell_mm": 25,
            "persist_cells": [],
            "dyn_cells": [],
            "points": fb["points"],
            "full": fb["full"],
        }
    st["isl"] = ISL
    st["work"] = WORK
    st["start"] = START
    st["known"] = KNOWN
    st["sys"] = _read_sys_health()
    return st


PAGE = """<!DOCTYPE html><html><head><meta charset="utf-8"><title>A_FIELD_LIGHT 实时点云 · 持久障碍 · 避障规划</title>
<style>
body{background:#111;color:#eee;font-family:monospace;margin:12px}
canvas{background:#161a1e;border:1px solid #444;margin-right:8px}
.bar{margin-bottom:8px;display:flex;gap:12px;align-items:center}
button{background:#b83820;color:#fff;border:none;padding:6px 12px;border-radius:4px;cursor:pointer;font-family:monospace}
button:hover{background:#d84828}
.tag{padding:2px 8px;border-radius:3px;background:#25303c}
</style>
</head><body>
<div class="bar">
  <strong>A_FIELD_LIGHT 实时地图 · 持久障碍记忆 · 0x51 规划路径</strong>
  <button onclick="clearObs()">清空持久障碍</button>
  <span id="badge" class="tag">连接中...</span>
  <span id="mapbadge" class="tag">建图状态...</span>
  <span id="lidarbadge" class="tag">雷达...</span>
  <span id="membadge" class="tag">内存...</span>
</div>
<canvas id="c" width="520" height="520"></canvas><canvas id="pc" width="520" height="520"></canvas>
<pre id="s" style="white-space:pre-wrap"></pre>
<script>
const S=200, O=20;
function X(x){return O+x*S;}
function Y(y){return O+(2.4-y)*S;}
function rect(g,r,fill,stroke){
  g.fillStyle=fill;
  g.fillRect(X(r[0]),Y(r[3]),(r[2]-r[0])*S,(r[3]-r[1])*S);
  g.strokeStyle=stroke;g.lineWidth=2;
  g.strokeRect(X(r[0]),Y(r[3]),(r[2]-r[0])*S,(r[3]-r[1])*S);
}
async function clearObs(){
  await fetch('/api/clear_obs',{method:'POST'});
}
function drawCar(g, cx, cy, yawDeg, live){
  g.save();
  g.translate(X(cx), Y(cy));
  // 场地 Y 向上、canvas Y 向下 => canvas 旋转角 = -yawDeg
  g.rotate(-yawDeg * Math.PI / 180);
  const w = 0.28 * S, h = 0.28 * S;
  g.fillStyle = live ? 'rgba(64,255,128,0.85)' : 'rgba(120,200,140,0.45)';
  g.strokeStyle = '#ffffff';
  g.lineWidth = 2;
  g.fillRect(-w/2, -h/2, w, h);
  g.strokeRect(-w/2, -h/2, w, h);
  // 车头朝向箭头（+X 局部方向）
  g.strokeStyle = '#111';
  g.lineWidth = 3;
  g.beginPath();
  g.moveTo(-4, 0);
  g.lineTo(w/2 + 8, 0);
  g.lineTo(w/2 - 2, -6);
  g.moveTo(w/2 + 8, 0);
  g.lineTo(w/2 - 2, 6);
  g.stroke();
  g.restore();
}
async function tick(){
  try {
    const d = await (await fetch('/api/grid')).json();
    const g = document.getElementById('c').getContext('2d');
    g.clearRect(0,0,520,520);

    // 场地背景 + 400mm 网格线
    g.fillStyle = '#1b222a';
    g.fillRect(X(0), Y(2.4), 2.4*S, 2.4*S);
    g.strokeStyle = '#2d3744'; g.lineWidth = 1;
    for(let k=0;k<=6;k++){
      g.beginPath(); g.moveTo(X(k*0.4),Y(0)); g.lineTo(X(k*0.4),Y(2.4)); g.stroke();
      g.beginPath(); g.moveTo(X(0),Y(k*0.4)); g.lineTo(X(2.4),Y(k*0.4)); g.stroke();
    }

    // 启停区、黄岛禁行区、工作区、已知固定结构
    for(const r of (d.start||[])) rect(g,r,'rgba(40,180,90,0.18)','#2e8b57');
    for(const r of (d.isl||[]))   rect(g,r,'rgba(220,50,50,0.35)','#ff5050');
    for(const r of (d.work||[]))  rect(g,r,'rgba(220,190,40,0.28)','#e0c030');
    for(const [name,r] of (d.known||[])){
      rect(g,r, name=='turntable'?'rgba(160,60,220,0.35)':'rgba(40,200,220,0.35)',
                name=='turntable'?'#c060ff':'#40d0e0');
    }

    // P6: 已保存的持久障碍（50mm 格，橙红高亮，车开走永不消失）
    const cellM = (d.cell_mm || 50) / 1000.0;
    const pcells = d.persist_cells || [];
    g.fillStyle = 'rgba(255,95,30,0.78)';
    g.strokeStyle = 'rgba(255,190,120,0.5)';
    g.lineWidth = 0.8;
    for(const [cx,cy] of pcells){
      const rx = X(cx*cellM), ry = Y((cy+1)*cellM), rw = cellM*S;
      g.fillRect(rx, ry, rw, rw);
      g.strokeRect(rx, ry, rw, rw);
    }

    // 瞬时动态障碍（未达确认帧数前，淡黄色）
    const dcells = d.dyn_cells || [];
    g.fillStyle = 'rgba(255,220,60,0.42)';
    for(const [cx,cy] of dcells){
      g.fillRect(X(cx*cellM), Y((cy+1)*cellM), cellM*S, cellM*S);
    }

    // P4: A* 规划路径（0x51 折线：亮绿粗线 + 拐点编号 + 目标十字）
    const rt = d.route || [];
    if(rt.length >= 2){
      g.strokeStyle = d.nav_active ? '#40ff80' : '#40d0b0';
      g.lineWidth = 4;
      g.beginPath();
      rt.forEach(([x,y], k) => { k ? g.lineTo(X(x),Y(y)) : g.moveTo(X(x),Y(y)); });
      g.stroke();
      g.font = 'bold 11px monospace';
      for(let k=1; k<rt.length; k++){
        const [x,y] = rt[k];
        g.fillStyle = '#40ff80';
        g.beginPath(); g.arc(X(x), Y(y), 5, 0, Math.PI*2); g.fill();
        g.fillStyle = '#ffffff';
        g.fillText('W'+k, X(x)+7, Y(y)-4);
      }
    }
    if(d.goal){
      const gx = X(d.goal[0]), gy = Y(d.goal[1]);
      g.strokeStyle = '#ffeb3b'; g.lineWidth = 2;
      g.beginPath();
      g.arc(gx, gy, 8, 0, Math.PI*2);
      g.moveTo(gx-12, gy); g.lineTo(gx+12, gy);
      g.moveTo(gx, gy-12); g.lineTo(gx, gy+12);
      g.stroke();
    }

    // 实时激光点云（按实时车位旋转平移后的场地坐标）
    const car = d.car || [2.238, 2.238];
    const pts = d.points || [];
    for(const [x,y] of pts){
      const near = Math.hypot(x-car[0], y-car[1]) < 1.0;
      g.fillStyle = near ? '#ff40ff' : '#40a0ff';
      const sz = near ? 3.5 : 2;
      g.fillRect(X(x)-sz/2, Y(y)-sz/2, sz, sz);
    }

    // P5: 实时移动车体 + 车头朝向箭头
    drawCar(g, car[0], car[1], d.car_yaw_deg || 0, !!d.pose_live);

    // 右图：车心实时全量点云（以实时 car 为圆心）
    const p = document.getElementById('pc').getContext('2d');
    p.clearRect(0,0,520,520);
    const F = d.full || [];
    let maxd = 1.5;
    for(const [x,y] of F){
      const dd = Math.hypot(x-car[0], y-car[1]);
      if(dd > maxd) maxd = dd;
    }
    maxd = Math.min(Math.ceil(maxd), 6);
    const PS = 240/maxd, CX = 260, CY = 260;
    p.strokeStyle = '#333'; p.fillStyle = '#777'; p.font = '10px monospace';
    for(let rr=1; rr<=maxd; rr++){
      p.beginPath(); p.arc(CX,CY,rr*PS,0,Math.PI*2); p.stroke();
      p.fillText(rr+'m', CX+rr*PS+2, CY-2);
    }
    p.strokeStyle = '#555';
    p.beginPath(); p.moveTo(CX-250,CY); p.lineTo(CX+250,CY); p.moveTo(CX,CY-250); p.lineTo(CX,CY+250); p.stroke();
    for(const [x,y] of F){
      const dx = (x-car[0])*PS, dy = (y-car[1])*PS;
      const dd = Math.hypot(x-car[0], y-car[1]);
      p.fillStyle = dd < 1.0 ? '#ff40ff' : '#40a0ff';
      p.fillRect(CX+dx-1.5, CY-dy-1.5, 3, 3);
    }
    // 车心朝向箭头
    const yawRad = -(d.car_yaw_deg || 0) * Math.PI / 180;
    p.strokeStyle = '#40ff80'; p.lineWidth = 3;
    p.beginPath(); p.moveTo(CX,CY); p.lineTo(CX+Math.cos(yawRad)*26, CY+Math.sin(yawRad)*26); p.stroke();
    p.fillStyle = '#40ff80'; p.fillRect(CX-4,CY-4,8,8);
    p.fillStyle = '#eee'; p.font = '12px monospace';
    p.fillText('实时点云(车心跟随,量程'+maxd+'m) 回波='+F.length+' seq='+d.seq, 8, 16);

    const badge = document.getElementById('badge');
    badge.textContent = (d.pose_live ? '0x50 实时位姿在线' : '等待 0x50 位姿') +
      ' | nav=' + (d.nav_active||0) + ' | 持久障碍=' + pcells.length + '格 | 拐点=' + (d.waypoints_mm||[]).length;
    badge.style.background = d.pose_live ? '#1b4d2e' : '#553a1a';

    const mb = document.getElementById('mapbadge');
    if (d.map_locked) {
      mb.textContent = '地图已锁定 (障碍已保留)';
      mb.style.background = '#1f4466';
    } else {
      mb.textContent = '建图开放 (赛前+补扫)';
      mb.style.background = '#2a5a30';
    }

    const lb = document.getElementById('lidarbadge');
    const lst = d.lidar_status || 'unknown';
    const lhz = d.scan_hz != null ? d.scan_hz : 0;
    if (lst === 'ok') {
      lb.textContent = '雷达 ' + lhz + 'Hz 正常';
      lb.style.background = '#1b4d2e';
    } else if (lst === 'restarting') {
      lb.textContent = '雷达断流·自动重启中';
      lb.style.background = '#a85a10';
    } else if (lst === 'stale' || lst === 'offline') {
      lb.textContent = '雷达断流 (' + lst + ')';
      lb.style.background = '#9e1c1c';
    } else {
      lb.textContent = '雷达 ' + lst + ' (' + lhz + 'Hz)';
      lb.style.background = '#444';
    }

    const sb = document.getElementById('membadge');
    const sys = d.sys || {};
    if (sys.mem_total_mb > 0) {
      sb.textContent = '内存 ' + sys.mem_used_mb + '/' + sys.mem_total_mb + 'MB (' + sys.mem_pct + '%) load ' + (sys.load1 || 0);
      sb.style.background = sys.mem_pct >= 85 ? '#9e1c1c' : (sys.mem_pct >= 75 ? '#a85a10' : '#1b4d2e');
    } else {
      sb.textContent = '内存 --';
      sb.style.background = '#444';
    }

    document.getElementById('s').textContent =
      '源=' + d.source + ' | 车位=(' + Math.round(car[0]*1000) + ',' + Math.round(car[1]*1000) + ')mm yaw=' + (d.car_yaw_deg||0) + '°' +
      ' | 目标=' + (d.goal ? '('+Math.round(d.goal[0]*1000)+','+Math.round(d.goal[1]*1000)+')mm' : '无') +
      ' | req=' + d.req_id + ' seq=' + d.plan_seq + ' st=' + d.plan_status +
      '\\n持久障碍(' + (d.cell_mm||25) + 'mm格)=' + pcells.length + ' | 瞬时动态格=' + dcells.length + ' | 雷达=' + lhz + 'Hz (' + lst + ') | 规划拐点(mm)=' + JSON.stringify(d.waypoints_mm||[]) +
      '\\n图例: 橙红格=赛前+补扫永久记住的障碍 亮绿折线+W1..Wn=0x51避障路径 黄十字=目标 绿车+箭头=实时位姿';
  } catch(e) {}
}
setInterval(tick, 350); tick();
</script></body></html>"""


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_POST(self):
        if self.path == "/api/clear_obs":
            try:
                with open(CLEAR_FLAG_FILE, "w", encoding="utf-8") as f:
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
        if self.path == "/api/grid":
            now = time.monotonic()
            with _API_CACHE_LOCK:
                if (now - _API_CACHE["t"]) >= _API_CACHE_TTL_SEC or not _API_CACHE["body"]:
                    _API_CACHE["body"] = json.dumps(build_api_payload(), separators=(",", ":")).encode("utf-8")
                    _API_CACHE["t"] = now
                body = _API_CACHE["body"]
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        else:
            body = PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(body)


def main():
    # 默认不启动重复的 ROS2 DDS 订阅节点（省 ~150MB 内存与 10Hz DDS 开销）；
    # 仅在脱离 field_lidar_planner 单独调试雷达时显式传 --fallback-ros 才启用。
    if "--fallback-ros" in sys.argv[1:]:
        _try_start_fallback_ros_sub()
    port = int(os.environ.get("FIELD_VIEWER_PORT", "8767"))
    srv = ThreadingHTTPServer(("0.0.0.0", port), _Handler)
    print(f"field_grid_viewer http://0.0.0.0:{port} state={STATE_FILE} side={SIDE}", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
