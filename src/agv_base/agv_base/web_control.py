"""手柄式网页控制节点：浏览器 → /cmd_vel。

HTTP 服务跑在后台线程，只修改共享状态；
真正的 /cmd_vel 由 ROS 定时器（20 Hz）在主线程发布，避免跨线程调 rclpy。

接口（与 WS63 那版保持一致）：
    GET /drive?v=1&h=0        前进        v=±1 前后, h=±1 左右
    GET /drive?v=1&h=-1       前进左转
    GET /cmd?c=stop           停车
    GET /cmd?c=spinleft       原地左转
    GET /cmd?c=spinright      原地右转
    GET /cmd?c=up / down      加速 / 减速
    GET /status               JSON 状态
"""

import base64
import json
import os
import numpy as np
import subprocess
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from std_msgs.msg import Bool, Float32, Int32, String
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

INDEX_HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>AGV 手柄</title>
<style>
  :root { --bg:#0d1117; --panel:#161b22; --line:#30363d; --fg:#c9d1d9; --green:#3fb950; --dim:#8b949e; }
  * { box-sizing:border-box; -webkit-tap-highlight-color:transparent; }
  body { margin:0; background:var(--bg); color:var(--fg);
         font-family:system-ui,-apple-system,"Noto Sans CJK SC",sans-serif;
         display:flex; justify-content:center; padding:14px; }
  .layout { width:min(1180px,100%); margin:0 auto; display:grid;
            grid-template-columns:minmax(0,660px) 360px; gap:14px; align-items:start;
            justify-content:center; }
  .side { display:grid; gap:10px; min-width:0; }
  .mapbox { display:grid; gap:8px; }
  @media (max-width: 900px) { .layout { grid-template-columns:1fr; } }
  .speed { background:var(--panel); border:1px solid var(--line); border-radius:14px;
           padding:16px 10px; text-align:center; }
  .speed b { display:block; font-size:46px; line-height:1.1; color:var(--green);
             font-variant-numeric:tabular-nums; }
  .speed small { color:var(--dim); font-size:15px; letter-spacing:.5px; }
  .row { display:grid; gap:10px; }
  .row.two { grid-template-columns:1fr 1fr; }
  button { background:var(--panel); color:var(--fg); border:1px solid var(--line);
           border-radius:14px; padding:22px 8px; font-size:20px; font-weight:600;
           user-select:none; touch-action:none; cursor:pointer; transition:.06s; }
  button.on { background:#1f6feb; border-color:#1f6feb; color:#fff; transform:scale(.97); }
  button.stop { background:#3d1418; border-color:#8b2c35; color:#ff7b72; font-size:22px; }
  button.stop.on { background:#8b2c35; color:#fff; }
  .muted { color:var(--dim); font-size:13px; text-align:center; line-height:1.5; }
  button.mini { padding:4px 10px; font-size:12px; border-radius:8px; margin-left:6px; }
  .navbox { background:var(--panel); border:1px solid var(--line); border-radius:14px; padding:10px; display:grid; gap:8px; }
  #cv { width:100%; height:auto; display:block; border-radius:10px; background:#7f7f7f;
        cursor:crosshair; touch-action:manipulation; }
  .navrow { display:flex; gap:10px; justify-content:center; }
  .navrow label { color:var(--dim); font-size:13px; display:flex; flex-direction:column; gap:3px; }
  .navrow input { width:130px; background:#0d1117; color:var(--fg); border:1px solid var(--line);
                  border-radius:8px; padding:8px; font-size:14px; text-align:center; }
  .navbtn { padding:14px 6px; font-size:16px; border-radius:10px; }
  .tool { padding:10px 6px; font-size:14px; border-radius:10px; }
  .tool.on { background:#1f6feb; border-color:#1f6feb; color:#fff; }
</style>
</head>
<body>
<div class="layout">
  <div class="navbox mapbox">
    <canvas id="cv" width="378" height="436"></canvas>
    <div class="muted">点地图选终点（红圈）→ 开始导航；蓝箭头是机器人</div>
  </div>

  <div class="side">
    <div class="speed">
      <b id="spd">0.0</b>
      <small><span id="kmh">0.00</span> km/h · 档 <span id="lv">8</span> · <span id="volt">--</span> V</small>
    </div>

    <div class="navbox">
      <div class="row two">
        <button id="btnGoalMode" class="tool on">点击设终点</button>
        <button id="btnInitMode" class="tool">重新定位</button>
      </div>
      <div class="navrow">
        <label>朝向 (°)<input id="gyaw" type="number" step="5" value="0"></label>
        <label>选择<input id="gtxt" type="text" readonly value="未选终点"></label>
      </div>
      <div class="row two">
        <button id="btnGo" class="navbtn">▶ 开始导航</button>
        <button id="btnCancel" class="navbtn">■ 取消导航</button>
      </div>
      <div class="row">
        <button class="stop" id="btnStopNav">■ 停 车</button>
      </div>
      <div class="muted" id="navmsg">导航：--</div>
      <div class="muted" id="guardmsg">警戒区：--</div>
    </div>

    <div class="muted" id="rotmsg">原地转：--</div>

    <div id="pad" style="display:grid;gap:10px">
    <div class="row two">
      <button id="fwd"   data-k="dir" data-v="1">▲ 前进</button>
      <button id="left"  data-k="turn" data-v="-1">◀ 左</button>
    </div>
    <div class="row two">
      <button id="back"  data-k="dir" data-v="-1">▼ 后退</button>
      <button id="right" data-k="turn" data-v="1">右 ▶</button>
    </div>
    <div class="row two">
      <button id="spinl">⟲ 原地左转</button>
      <button id="spinr">原地右转 ⟳</button>
    </div>
    <div class="row">
      <button class="stop" id="stop">■ 停 车</button>
    </div>
    <div class="row two">
      <button id="up" style="font-size:19px">＋ 加速</button>
      <button id="down" style="font-size:19px">− 减速</button>
    </div>
    <div class="muted">
      <button class="mini" id="reset">重新建图</button>
    </div>
    <div class="muted">可同时按「前进 + 左/右」走弧线；松开即停</div>
    </div>
  </div>
</div>

<script>
// dir: 1 前进 / -1 后退 / 0 停        turn: -1 左 / 1 右 / 0 直行
const held = new Map();      // pointerId -> {k, v}
const keys = new Set();      // 键盘按下的键
const keyState = { dir: 0, turn: 0 };
const st = { dir: 0, turn: 0 };
let keep = null, level = 8, keepUrl = null;

const KEYMAP = {
  'arrowup':    ['dir', 1], 'w': ['dir', 1],
  'arrowdown':  ['dir', -1], 's': ['dir', -1],
  'arrowleft':  ['turn', -1], 'a': ['turn', -1],
  'arrowright': ['turn', 1], 'd': ['turn', 1],
};

function send(url) { fetch(url).catch(() => {}); }

// 合并「触摸按住」和「键盘按住」两种输入源
function merged() {
  let d = 0, t = 0;
  for (const r of held.values()) { if (r.k === 'dir') d = r.v; else t = r.v; }
  if (keyState.dir)  d = keyState.dir;
  if (keyState.turn) t = keyState.turn;
  st.dir = d; st.turn = t;

  if (!d && !t) { send('/cmd?c=stop'); stopKeep(); return; }
  keepUrl = null;
  send(`/drive?v=${d}&h=${t}`);
  startKeep();
}

function startKeep() {
  if (keep) return;
  keep = setInterval(() => {
    if (keepUrl) send(keepUrl);
    else if (st.dir || st.turn) send(`/drive?v=${st.dir}&h=${st.turn}`);
  }, 400);
}
function stopKeep() { if (keep) { clearInterval(keep); keep = null; } keepUrl = null; }

// ---------- 触摸/鼠标 ----------
document.querySelectorAll('button[data-k]').forEach(btn => {
  const k = btn.dataset.k, v = parseInt(btn.dataset.v, 10);
  btn.addEventListener('pointerdown', e => {
    e.preventDefault();
    try { btn.setPointerCapture(e.pointerId); } catch (x) {}
    held.set(e.pointerId, { k, v, el: btn });
    btn.classList.add('on');
    merged();
  });
  const up = e => {
    if (!held.has(e.pointerId)) return;
    held.delete(e.pointerId);
    btn.classList.remove('on');
    merged();
  };
  btn.addEventListener('pointerup', up);
  btn.addEventListener('pointercancel', up);
});

// ---------- 原地转（按住） ----------
function spin(btn, dir) {
  const cmd = '/cmd?c=' + (dir > 0 ? 'spinleft' : 'spinright');
  btn.addEventListener('pointerdown', e => {
    e.preventDefault();
    try { btn.setPointerCapture(e.pointerId); } catch (x) {}
    btn.classList.add('on');
    st.dir = st.turn = 0; held.clear();
    send(cmd);
    stopKeep(); keepUrl = cmd; startKeep();   // 按住期间保活，否则 1.5s 后 deadman 会停
  });
  const up = () => { btn.classList.remove('on'); stopKeep(); send('/cmd?c=stop'); };
  btn.addEventListener('pointerup', up);
  btn.addEventListener('pointercancel', up);
}
spin(document.getElementById('spinl'), 1);
spin(document.getElementById('spinr'), -1);

// ---------- 原地转指定角度（chassis 内 IMU 闭环） ----------
function rotSend(deg) {
  fetch('/rotate?deg=' + deg).then(r => r.json()).then(j => {
    if (!j.ok) alert(j.msg || '失败');
  }).catch(() => {});
}
// ---------- 停车按钮：取消导航 + 停止原地转 + 释放手动键 ----------
document.getElementById('btnStopNav').onclick = () => {
  releaseAll();
  fetch('/cancel_goal').then(r => r.json()).catch(() => {});
};

// ---------- 停车 ----------
document.getElementById('stop').addEventListener('pointerdown', e => {
  e.preventDefault();
  releaseAll();
});

function releaseAll() {
  held.clear(); keys.clear(); keyState.dir = keyState.turn = 0;
  st.dir = st.turn = 0;
  document.querySelectorAll('button.on').forEach(b => b.classList.remove('on'));
  stopKeep();
  send('/cmd?c=stop');
}

// ---------- 键盘 ----------
window.addEventListener('keydown', e => {
  const m = KEYMAP[e.key.toLowerCase()];
  if (!m) return;
  e.preventDefault();
  if (keys.has(e.key)) return;
  keys.add(e.key);
  keyState[m[0]] = m[1];
  merged();
});
window.addEventListener('keyup', e => {
  const m = KEYMAP[e.key.toLowerCase()];
  if (!m) return;
  keys.delete(e.key);
  const still = [...keys].some(k => KEYMAP[k.toLowerCase()][0] === m[0]);
  if (!still) keyState[m[0]] = 0;
  merged();
});

// ---------- 加速/减速 ----------
document.getElementById('up').addEventListener('pointerdown', e => {
  e.preventDefault();
  level = Math.min(20, level + 1);
  send('/cmd?c=up');
});
document.getElementById('down').addEventListener('pointerdown', e => {
  e.preventDefault();
  level = Math.max(3, level - 1);
  send('/cmd?c=down');
});

// ---------- 安全：失焦即停 ----------
document.addEventListener('visibilitychange', () => { if (document.hidden) releaseAll(); });
window.addEventListener('blur', releaseAll);

document.getElementById('reset').addEventListener('pointerdown', async e => {
  e.preventDefault();
  if (!confirm('清空当前地图并重新开始建图？')) return;
  const r = await fetch('/reset-slam').then(x => x.json()).catch(() => ({ ok: false }));
  alert(r.ok ? '已重置建图服务' : ('重置失败: ' + (r.msg || '')));
});

// ---------- 地图 / 导航 ----------
let MAP = null, MAPIMG = null, GOAL = null, ROBOT = [0, 0, 0], GUARD = null;
let relocT = 0;
function navOk(u) {
  fetch(u).then(r => r.json()).then(j => { if (!j.ok) alert(j.msg || '失败'); }).catch(() => {});
}
document.getElementById('btnGoalMode').classList.add('on');
document.getElementById('btnInitMode').onclick = () => {
  relocT = Date.now() + 15000;
  navOk('/relocalize');
  document.getElementById('navmsg').textContent = '重新定位中…（约 10~15 秒）';
};
document.getElementById('btnGo').onclick = () => {
  if (!GOAL) { alert('请先在地图上点击选择终点'); return; }
  const yaw = document.getElementById('gyaw').value;
  navOk(`/goal?x=${GOAL.x.toFixed(2)}&y=${GOAL.y.toFixed(2)}&yaw=${yaw}`);
};
document.getElementById('btnCancel').onclick = () => navOk('/cancel_goal');

const cv = document.getElementById('cv');
cv.addEventListener('click', ev => {
  if (!MAP) return;
  const r = cv.getBoundingClientRect();
  const px = (ev.clientX - r.left) / r.width * cv.width;
  const py = (ev.clientY - r.top) / r.height * cv.height;
  const S = cv.width / MAP.w;
  const wx = MAP.ox + (px / S) * MAP.res;
  const wy = MAP.oy + MAP.h * MAP.res - (py / S) * MAP.res;
  GOAL = { x: wx, y: wy };
  const yaw = Math.round(Math.atan2(wy - ROBOT[1], wx - ROBOT[0]) * 180 / Math.PI);
  document.getElementById('gyaw').value = yaw;
  document.getElementById('gtxt').value = `终点 (${wx.toFixed(2)}, ${wy.toFixed(2)})`;
  redraw();
});

function buildMap(g) {
  const m = MAP;
  const off = document.createElement('canvas');
  off.width = m.w; off.height = m.h;
  const ictx = off.getContext('2d');
  const img = ictx.createImageData(m.w, m.h);
  let bin;
  try { bin = atob(g.grid); } catch (e) { return; }
  for (let j = 0; j < m.h; j++) {
    const src = j * m.w, dst = (m.h - 1 - j) * m.w;
    for (let i = 0; i < m.w; i++) {
      const v = bin.charCodeAt(src + i) & 0xFF;
      let c;
      if (v === 255) c = 128;
      else c = Math.max(0, Math.min(255, Math.round(255 - v * 2.55)));
      const o = (dst + i) * 4;
      img.data[o] = c; img.data[o+1] = c; img.data[o+2] = c; img.data[o+3] = 255;
    }
  }
  ictx.putImageData(img, 0, 0);
  MAPIMG = off;
}

function redraw() {
  if (!MAP || !MAPIMG) return;
  if (cv.width !== MAP.w * 2) { cv.width = MAP.w * 2; cv.height = MAP.h * 2; }
  const S = cv.width / MAP.w;
  const ctx = cv.getContext('2d');
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(MAPIMG, 0, 0, cv.width, cv.height);
  const P = (x, y) => [ (x - MAP.ox) / MAP.res * S, (MAP.h - (y - MAP.oy) / MAP.res) * S ];
  if (MAP.path && MAP.path.length > 1) {
    ctx.strokeStyle = '#00e5ff'; ctx.lineWidth = Math.max(1, S * 0.5);
    ctx.beginPath();
    MAP.path.forEach((p, i) => { const q = P(p[0], p[1]); i ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]); });
    ctx.stroke();
  }
  if (GOAL) {
    const q = P(GOAL.x, GOAL.y);
    ctx.beginPath(); ctx.arc(q[0], q[1], Math.max(3, S * 1.8), 0, Math.PI * 2);
    ctx.strokeStyle = '#ff4040'; ctx.lineWidth = Math.max(1.5, S * 0.6); ctx.stroke();
    ctx.fillStyle = '#ff4040';
    ctx.beginPath(); ctx.arc(q[0], q[1], Math.max(1.5, S * 0.7), 0, Math.PI * 2); ctx.fill();
  }
  const rq = P(ROBOT[0], ROBOT[1]);
  const th = ROBOT[2], L = Math.max(4, S * 2.4);
  ctx.fillStyle = '#1f6feb';
  ctx.beginPath();
  ctx.moveTo(rq[0] + Math.cos(th) * L, rq[1] - Math.sin(th) * L);
  ctx.lineTo(rq[0] + Math.cos(th + 2.4) * L * 0.6, rq[1] - Math.sin(th + 2.4) * L * 0.6);
  ctx.lineTo(rq[0] + Math.cos(th - 2.4) * L * 0.6, rq[1] - Math.sin(th - 2.4) * L * 0.6);
  ctx.closePath(); ctx.fill();
  // 警戒区（0.5 m 虚线圈，入侵变红）
  if (GUARD && GUARD.r) {
    const rr = GUARD.r / MAP.res * S;
    const warn = !!GUARD.warn;
    ctx.beginPath(); ctx.arc(rq[0], rq[1], rr, 0, Math.PI * 2);
    ctx.setLineDash([Math.max(3, S * 1.5), Math.max(2, S * 1.0)]);
    ctx.strokeStyle = warn ? '#ff5252' : '#2ea043';
    ctx.lineWidth = Math.max(1.2, S * 0.6);
    ctx.stroke(); ctx.setLineDash([]);
    if (warn) { ctx.fillStyle = 'rgba(255,82,82,0.15)'; ctx.fill(); }
  }
}

async function refreshMap() {
  try {
    const m = await fetch('/mapjson').then(r => r.json());
    if (!m.ready) return;
    const changed = !MAP || MAP.stamp !== m.stamp;
    MAP = m; ROBOT = m.robot || [0, 0, 0];
    if (changed) {
      const g = await fetch('/mapgrid').then(r => r.json());
      if (g.ready) buildMap(g);
    }
    redraw();
  } catch (e) {}
}

// ---------- 状态轮询 ----------
async function poll() {
  try {
    const r = await fetch('/status'); const s = await r.json();
    document.getElementById('spd').textContent = (s.spd / 10).toFixed(1);
    document.getElementById('kmh').textContent = (s.spd / 1000 * 3.6).toFixed(2);
    document.getElementById('lv').textContent = s.speed;
    document.getElementById('volt').textContent = s.volt ? (s.volt / 1000).toFixed(2) : '--';
    level = s.speed;
    const nm = document.getElementById('navmsg');
    if (Date.now() < relocT) {
      nm.textContent = '重新定位中…（约 10~15 秒）';
    } else if (s.nav) {
      let d = null;
      try { d = JSON.parse(s.nav); } catch (e) {}
      if (d) {
        const names = { idle:'空闲', sending:'发送目标', prealign:'原地转向', planning:'规划路线', running:'导航中',
                        aligning:'对准朝向', succeeded:'已到达', failed:'失败', canceled:'已取消' };
        nm.textContent = '导航：' + (names[d.state] || d.state) +
          (d.remaining != null ? ('，剩余 ' + d.remaining + ' m') : '') +
          (d.message ? ('（' + d.message + '）') : '');
      } else {
        nm.textContent = '导航：' + s.nav;
      }
    } else if (s.drive === false) {
      nm.textContent = '导航模式（手动驾驶已禁用）';
    }
    const pad = document.getElementById('pad');
    if (pad) pad.style.display = (s.drive === false) ? 'none' : '';
    const rm = document.getElementById('rotmsg');
    if (rm) {
      let rd = null;
      try { rd = s.rot ? JSON.parse(s.rot) : null; } catch (e) {}
      if (rd && rd.active) {
        rm.textContent = '原地转中：目标 ' + rd.target_deg + '° 已转 ' + rd.moved_deg +
          '°（误差 ' + rd.err_deg + '°，' + rd.src + '）';
      } else if (rd && rd.reason === 'done') {
        rm.textContent = '原地转完成：目标 ' + rd.target_deg + '° 实际 ' + rd.moved_deg +
          '°（误差 ' + rd.err_deg + '°）';
      } else if (rd) {
        rm.textContent = '原地转中止（' + rd.reason + '）';
      }
    }
    try { GUARD = s.guard ? JSON.parse(s.guard) : null; } catch (e) { GUARD = null; }
    const gm = document.getElementById('guardmsg');
    if (gm && GUARD) {
      gm.textContent = '警戒区 ' + GUARD.r + ' m：最近障碍 ' +
        (GUARD.min == null ? '--' : GUARD.min.toFixed(2) + ' m') +
        (GUARD.warn ? '  ⚠ 已进入 → 减速' : '  ✓');
    }
  } catch (e) {}
  refreshMap();
  setTimeout(poll, 150);
}
poll();
</script>
</body>
</html>"""


class WebControl(Node):

    def __init__(self):
        super().__init__('web_control')

        p = self.declare_parameter
        self.port = int(p('port', 8080).value)
        self.max_v = float(p('max_linear', 0.25).value)   # 最高档对应的线速度
        self.turn_rate = float(p('turn_rate', 0.8).value)  # 弧线转弯角速度
        self.spin_rate = float(p('spin_rate', 1.4).value)  # 原地转角速度
        self.deadman = float(p('deadman_s', 1.5).value)    # 网页多久没指令就停
        self.drive_enabled = bool(p('drive_enabled', True).value)  # 导航模式设 False：不发布 cmd_vel
        self.nav_status = ''
        self.rot_status = None
        self.guard_status = ''

        # TF：拿到 map 坐标系下的车体位姿（只有客户端在看地图时才查询，开销很小）
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.lock = threading.Lock()
        self.state = {'v': 0, 'h': 0, 'pivot': 0, 'speed': 8, 'last': 0.0}
        self.spd_mm = 0.0
        self.volt = 0
        self.cmd_x = 0.0
        self.cmd_z = 0.0

        # 电池电压：chassis_node 独占 I2C 读后发布到 battery_mv，这里只订阅
        self.volt_t = 0.0

        self.icp_on = bool(p('icp', True).value)
        self.icp_points = int(p('icp_points', 100).value)
        self._icp_ref = None
        self._map_key = None
        self._map_pts = None
        self._map_pts_key = None
        self._scan_built_t = 0.0
        # 预计算每个 bin 的 cos/sin（720 个），避免每帧重复算三角函数
        self._pre_cos = [math.cos(-math.pi + i * 2 * math.pi / 720) for i in range(720)]
        self._pre_sin = [math.sin(-math.pi + i * 2 * math.pi / 720) for i in range(720)]
        self._omega = 0.0
        self._last_yaw = None
        self._last_yaw_t = None
        # 网页地图：/map（latched）+ /plan
        self.map_msg = None
        self.plan_msg = None
        self._grid_key = None
        self._grid_b64 = None
        self._grid_stamp = ''

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        # 导航模式用：目标 / 取消 / 初始位姿 / 导航状态
        self.goal_pub = self.create_publisher(PoseStamped, 'nav_goal_request', 10)
        self.reloc_pub = self.create_publisher(Bool, 'relocalize', 10)
        self.cancel_pub = self.create_publisher(Bool, 'goal_cancel', 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.rot_pub = self.create_publisher(Float32, 'cmd_rotate_deg', 5)
        self.create_subscription(String, 'nav_status', self.on_nav_status, 10)
        self.create_subscription(String, 'rotate_status', self.on_rot_status, 10)
        self.create_subscription(String, 'guard_status', self.on_guard, 5)
        self.create_subscription(Odometry, 'odom', self.on_odom, 20)
        self.create_subscription(Int32, 'battery_mv', self.on_batt, 5)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, map_qos)
        self.create_subscription(Path, 'plan', self.on_plan, 10)
        self.create_timer(0.05, self.on_timer)     # 20 Hz 持续下发

        self.httpd = None
        threading.Thread(target=self._serve, daemon=True).start()
        self.get_logger().info('网页控制已启动: http://<板子IP>:%d/' % self.port)

    # ---------- ROS ----------
    def on_batt(self, msg: Int32):
        self.volt = int(msg.data)
        self.volt_t = time.time()

    def on_nav_status(self, msg: String):
        self.nav_status = msg.data

    def on_rot_status(self, msg: String):
        self.rot_status = msg.data

    def on_guard(self, msg: String):
        self.guard_status = msg.data

    def on_map(self, msg: OccupancyGrid):
        self.map_msg = msg

    def on_plan(self, msg: Path):
        self.plan_msg = msg

    def _map_stamp(self):
        m = self.map_msg
        if m is None:
            return ''
        i = m.info
        return '%d.%d.%d.%d.%.2f.%.2f.%.3f' % (
            i.width, i.height, m.header.stamp.sec, m.header.stamp.nanosec,
            i.origin.position.x, i.origin.position.y, i.resolution)

    def get_map_meta(self):
        m = self.map_msg
        if m is None:
            return {'ready': False}
        x, y, th = self._robot_pose()
        path = []
        if self.plan_msg is not None:
            ps = self.plan_msg.poses
            step = max(1, len(ps) // 80)
            path = [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)]
                    for p in ps[::step]]
        i = m.info
        return {
            'ready': True,
            'w': i.width, 'h': i.height,
            'res': i.resolution,
            'ox': i.origin.position.x, 'oy': i.origin.position.y,
            'stamp': self._map_stamp(),
            'robot': [round(x, 3), round(y, 3), round(th, 3)],
            'path': path,
        }

    def get_map_grid(self):
        m = self.map_msg
        if m is None:
            return {'ready': False}
        key = self._map_stamp()
        if key != self._grid_key:
            try:
                self._grid_b64 = base64.b64encode(
                    bytes((v & 0xFF) for v in m.data)).decode()
            except Exception:
                return {'ready': False}
            self._grid_key = key
            self._grid_stamp = key
        return {'ready': True, 'stamp': self._grid_stamp, 'grid': self._grid_b64}

    def on_scan(self, msg: LaserScan):
        self.scan_msg = msg
        # 没有客户端在看就跳过 JSON 组装（省 CPU）
        if time.time() - self.scan_req_t > 5.0:
            return
        now_t = time.time()
        if now_t - self._scan_built_t < 0.3:
            return          # 页面 2 Hz 轮询，不需要每帧都重建
        self._scan_built_t = now_t
        stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # 用 TF 把激光点从 laser 坐标系变换到 map 坐标系
        # （TF 里已经包含编码器+陀螺仪融合和 slam 的扫描匹配修正）
        try:
            tr = self.tf_buffer.lookup_transform('map', msg.header.frame_id, rclpy.time.Time.from_msg(msg.header.stamp))
            tx = tr.transform.translation.x
            ty = tr.transform.translation.y
            q = tr.transform.rotation
            th = math.atan2(2 * (q.w * q.z + q.x * q.y),
                            1 - 2 * (q.y * q.y + q.z * q.z))
            ct, st_ = math.cos(th), math.sin(th)
            have_tf = True
        except Exception:
            tx = ty = th = 0.0
            have_tf = False

        # 估计角速度（用于逐点去畸变）：相邻两帧 yaw 的变化
        if have_tf:
            if self._last_yaw is not None and self._last_yaw_t is not None:
                dt = (stamp_sec - self._last_yaw_t)
                if 1e-3 < dt < 0.5:
                    dyaw = math.atan2(math.sin(th - self._last_yaw),
                                      math.cos(th - self._last_yaw))
                    self._omega = 0.7 * self._omega + 0.3 * (dyaw / dt)
            self._last_yaw, self._last_yaw_t = th, stamp_sec
        omega = self._omega
        dt_bin = msg.time_increment if msg.time_increment > 0 else 0.0
        n_pts = len(msg.ranges)

        n_bins = len(msg.ranges)
        tbl = n_bins == 720
        pts = []
        for i, v in enumerate(msg.ranges):
            if math.isfinite(v) and 0.05 < v < 15.0:
                if tbl:
                    x = v * self._pre_cos[i]
                    y = v * self._pre_sin[i]
                else:
                    a = msg.angle_min + i * msg.angle_increment
                    x = v * math.cos(a)
                    y = v * math.sin(a)
                if hasattr(self, '_omega') and dt_bin > 0 and abs(omega) > 0.05:
                    # 该点采集时刻相对帧中点的时间差 → 反向旋转补偿
                    da = -omega * ((i - n_pts / 2.0) * dt_bin)
                    ca, sa = math.cos(da), math.sin(da)
                    x, y = ca * x - sa * y, sa * x + ca * y
                if have_tf:
                    X = tx + ct * x - st_ * y
                    Y = ty + st_ * x + ct * y
                else:
                    X, Y = x, y
                pts.append((round(X, 2), round(Y, 2)))
        # ---- 帧间匹配：用共同观测到的点估计残差并补偿 ----
        corr = [0.0, 0.0, 0.0]
        if self.icp_on and len(pts) > 40:
            arr = np.asarray(pts, dtype=np.float64)
            # 抽稀，控制 CPU
            step = max(1, len(arr) // self.icp_points)
            sub = arr[::step]
            ref = self._map_points()
            if ref is not None and len(ref) >= 12:
                dx, dy, dth = self._icp(ref[::max(1, len(ref)//self.icp_points)], sub)
                # 合理性检查，避免误匹配把图带飞
                if abs(dx) < 0.25 and abs(dy) < 0.25 and abs(dth) < 0.25:
                    c, s_ = math.cos(dth), math.sin(dth)
                    pts = [(round(c * x - s_ * y + dx, 2),
                            round(s_ * x + c * y + dy, 2)) for x, y in pts]
                    corr = [round(dx, 3), round(dy, 3), round(dth, 4)]


        self.scan_json = json.dumps(
            {'ready': True, 'map_frame': have_tf, 'corr': corr, 'pts': pts}).encode()

    # ---------------- 帧间扫描匹配（ICP） ----------------
    @staticmethod
    def _nn_pairs(A, B, max_d=0.12):
        """向量化最近邻：对 B 每点在 A 中找最近点，返回配对索引。"""
        if len(A) == 0 or len(B) == 0:
            return np.array([], dtype=int), np.array([], dtype=int)
        # 分块，避免内存爆炸
        ia, ib = [], []
        for s0 in range(0, len(B), 64):
            blk = B[s0:s0 + 64]
            D = ((blk[:, None, :] - A[None, :, :]) ** 2).sum(axis=2)
            idx = D.argmin(axis=1)
            dmin = D[np.arange(len(blk)), idx]
            m = dmin < max_d * max_d
            ia.extend(idx[m].tolist())
            ib.extend((np.arange(len(blk))[m] + s0).tolist())
        return np.array(ia, dtype=int), np.array(ib, dtype=int)

    def _icp(self, ref, cur, iters=4):
        """点到点 ICP（向量化），返回 (dx, dy, dth)。"""
        if len(ref) < 15 or len(cur) < 15:
            return 0.0, 0.0, 0.0
        R = np.eye(2); t = np.zeros(2)
        for _ in range(iters):
            moved = cur @ R.T + t
            ia, ib = self._nn_pairs(ref, moved)
            if len(ia) < 12:
                break
            A, B = ref[ia], moved[ib]
            ca, cb = A.mean(0), B.mean(0)
            H = (B - cb).T @ (A - ca)
            U, _, Vt = np.linalg.svd(H)
            Rk = Vt.T @ U.T
            if np.linalg.det(Rk) < 0:
                Vt[-1] *= -1
                Rk = Vt.T @ U.T
            tk = ca - Rk @ cb
            R = Rk @ R
            t = Rk @ t + tk
        dth = math.atan2(R[1, 0], R[0, 0])
        return float(t[0]), float(t[1]), dth

    def _map_points(self):
        """把地图里的障碍格中心转成世界坐标点集（缓存）。"""
        m = self.map_msg
        if m is None:
            return None
        key = (m.header.stamp.sec, m.header.stamp.nanosec)
        if key == self._map_pts_key and self._map_pts is not None:
            return self._map_pts
        res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        W, H = m.info.width, m.info.height
        pts = []
        data = m.data
        for y in range(H):
            base = y * W
            for x in range(W):
                if data[base + x] > 50:
                    pts.append((ox + (x + 0.5) * res, oy + (y + 0.5) * res))
        self._map_pts_key = key
        self._map_pts = np.asarray(pts, dtype=np.float64) if pts else None
        return self._map_pts

    def _robot_pose(self):
        """优先用 TF map→base_link（地图坐标系），拿不到再退回 /odom"""
        try:
            tr = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            t = tr.transform.translation
            q = tr.transform.rotation
            th = math.atan2(2 * (q.w * q.z + q.x * q.y),
                            1 - 2 * (q.y * q.y + q.z * q.z))
            return t.x, t.y, th
        except Exception:
            return getattr(self, 'x', 0.0), getattr(self, 'y', 0.0), getattr(self, 'th', 0.0)

    def update_map_json(self):
        if time.time() - self.map_req_t > 5.0:
            return          # 没人看地图，不生成
        m = self.map_msg
        if m is None:
            self.map_json = b'{"ready":false}'
            return
        # 地图没变就不重新编码（base64 整张图很费 CPU）
        stamp_key = (m.header.stamp.sec, m.header.stamp.nanosec,
                     m.info.width, m.info.height)
        if stamp_key == self._map_key and self.map_json != b'{"ready":false}':
            return
        self._map_key = stamp_key
        x, y, th = self._robot_pose()
        try:
            grid = base64.b64encode(bytes((v & 0xFF) for v in m.data)).decode()
        except Exception:
            return
        self.map_json = json.dumps({
            'ready': True,
            'w': m.info.width, 'h': m.info.height,
            'res': m.info.resolution,
            'ox': m.info.origin.position.x, 'oy': m.info.origin.position.y,
            'robot': [round(x, 3), round(y, 3), round(th, 3)],
            'grid': grid,
        }).encode()

    def on_odom(self, msg: Odometry):
        self.spd_mm = msg.twist.twist.linear.x * 1000.0
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.x, self.y = p.x, p.y
        self.th = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))

    def build_cmd(self, v, h, pivot, level):
        speed_ms = self.max_v * level / 20.0
        cmd = Twist()
        if pivot > 0:
            cmd.angular.z = self.spin_rate
        elif pivot < 0:
            cmd.angular.z = -self.spin_rate
        else:
            cmd.linear.x = speed_ms * v
            # h=+1 表示右转，ROS 里右转是负角速度（顺时针），所以取负号；
            # 倒车时左右要反过来（和汽车倒车打方向一致），乘上行驶方向符号
            dir_sign = 1.0 if v >= 0 else -1.0
            cmd.angular.z = -self.turn_rate * h * dir_sign
        return cmd

    def publish_now(self):
        """收到指令立刻下发一次（不等定时器），定时器继续负责保活。"""
        if not self.drive_enabled:
            return
        with self.lock:
            st = dict(self.state)
        now = time.time()
        v, h, pivot = st['v'], st['h'], st['pivot']
        if now - st['last'] > self.deadman:
            v = h = pivot = 0
        cmd = self.build_cmd(v, h, pivot, st['speed'])
        self.cmd_x, self.cmd_z = cmd.linear.x, cmd.angular.z
        self.pub.publish(cmd)

    def on_timer(self):
        if not self.drive_enabled:
            return      # 导航模式：/cmd_vel 交给 Nav2（velocity_smoother）
        with self.lock:
            st = dict(self.state)
        now = time.time()
        v, h, pivot = st['v'], st['h'], st['pivot']
        level = st['speed']

        # 网页失联 → 停车
        if now - st['last'] > self.deadman:
            v = h = pivot = 0

        cmd = self.build_cmd(v, h, pivot, level)
        self.cmd_x, self.cmd_z = cmd.linear.x, cmd.angular.z
        self.pub.publish(cmd)
        # 同时写文件：DDS 不稳时底盘可以直接读这个（后备通道）
        try:
            tmp = '/tmp/agv_cmd.json.tmp'
            with open(tmp, 'w') as f:
                json.dump({'x': cmd.linear.x, 'z': cmd.angular.z, 't': time.time()}, f)
            os.replace(tmp, '/tmp/agv_cmd.json')
        except Exception:
            pass

    # ---------- HTTP ----------
    def _serve(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _json(self, obj):
                b = json.dumps(obj).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(b)))
                self.end_headers()
                self.wfile.write(b)

            def do_GET(self):
                u = urlparse(self.path)
                q = parse_qs(u.query)
                with node.lock:
                    st = node.state

                if u.path == '/':
                    b = INDEX_HTML.encode()
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(b)))
                    self.end_headers()
                    self.wfile.write(b)
                    return

                if u.path == '/reset-slam':
                    if not node.drive_enabled:
                        self._json({'ok': False, 'msg': '导航模式下不能重新建图，请先切回建图模式'})
                        return
                    try:
                        # 现在所有节点都在 agv-base 一个服务里 → 重启它即重置地图
                        # 延迟 1 秒执行，先把 HTTP 响应返回给页面
                        subprocess.Popen(
                            ['/bin/sh', '-c',
                             'sleep 1; /usr/bin/sudo -n /usr/bin/systemctl restart agv-base'],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                        ok, msg = True, ''
                    except Exception as e:
                        ok, msg = False, str(e)
                    self._json({'ok': ok, 'msg': msg})
                    return

                if u.path == '/status':
                    px, py, pth = node._robot_pose()
                    self._json({
                        'v': st['v'], 'h': st['h'], 'pivot': st['pivot'],
                        'speed': st['speed'],
                        'spd': int(node.spd_mm),
                        'volt': node.volt,
                        'cmd_x': round(node.cmd_x, 3),
                        'cmd_z': round(node.cmd_z, 3),
                        'link': 'OK' if (time.time() - node.volt_t) < 3.0 else 'NO',
                        'drive': node.drive_enabled,
                        'nav': node.nav_status,
                        'rot': node.rot_status,
                        'guard': node.guard_status,
                        'pose': [round(px, 3), round(py, 3), round(pth, 3)],
                    })
                    return

                if u.path == '/mapjson':
                    self._json(node.get_map_meta())
                    return

                if u.path == '/mapgrid':
                    self._json(node.get_map_grid())
                    return

                if u.path == '/pose':
                    px, py, pth = node._robot_pose()
                    self._json({'ok': 1, 'x': round(px, 3), 'y': round(py, 3),
                                'yaw': round(pth, 3)})
                    return

                if u.path == '/goal':
                    try:
                        gx = float(q.get('x', ['0'])[0])
                        gy = float(q.get('y', ['0'])[0])
                        gyaw = float(q.get('yaw', ['0'])[0])   # 度
                    except Exception as e:
                        self._json({'ok': 0, 'msg': '参数错误: %s' % e}); return
                    g = PoseStamped()
                    g.header.frame_id = 'map'
                    g.header.stamp = node.get_clock().now().to_msg()
                    g.pose.position.x = gx
                    g.pose.position.y = gy
                    g.pose.orientation.z = math.sin(math.radians(gyaw) / 2.0)
                    g.pose.orientation.w = math.cos(math.radians(gyaw) / 2.0)
                    node.goal_pub.publish(g)
                    self._json({'ok': 1, 'x': gx, 'y': gy, 'yaw': gyaw})
                    return

                if u.path == '/cancel_goal':
                    node.cancel_pub.publish(Bool(data=True))
                    self._json({'ok': 1})
                    return

                if u.path == '/relocalize':
                    node.reloc_pub.publish(Bool(data=True))
                    self._json({'ok': 1})
                    return

                if u.path == '/initialpose':
                    try:
                        ix = float(q.get('x', ['0'])[0])
                        iy = float(q.get('y', ['0'])[0])
                        iyaw = float(q.get('yaw', ['0'])[0])   # 度
                    except Exception as e:
                        self._json({'ok': 0, 'msg': '参数错误: %s' % e}); return
                    ip = PoseWithCovarianceStamped()
                    ip.header.frame_id = 'map'
                    ip.header.stamp = node.get_clock().now().to_msg()
                    ip.pose.pose.position.x = ix
                    ip.pose.pose.position.y = iy
                    ip.pose.pose.orientation.z = math.sin(math.radians(iyaw) / 2.0)
                    ip.pose.pose.orientation.w = math.cos(math.radians(iyaw) / 2.0)
                    cov = [0.0] * 36
                    cov[0] = 0.25; cov[7] = 0.25; cov[35] = 0.0685
                    ip.pose.covariance = cov
                    node.init_pub.publish(ip)
                    self._json({'ok': 1, 'x': ix, 'y': iy, 'yaw': iyaw})
                    return

                if u.path == '/drive':
                    if not node.drive_enabled:
                        self._json({'ok': 0, 'msg': '导航模式下手动驾驶已禁用'})
                        return
                    with node.lock:
                        st['v'] = int(q.get('v', ['0'])[0])
                        st['h'] = int(q.get('h', ['0'])[0])
                        st['pivot'] = 0
                        st['last'] = time.time()
                    self._json({'ok': 1})
                    return

                if u.path == '/rotate':
                    if not node.drive_enabled:
                        navst = ''
                        try:
                            navst = json.loads(node.nav_status or '{}').get('state', '')
                        except Exception:
                            navst = ''
                        if navst in ('running', 'sending', 'aligning'):
                            self._json({'ok': 0, 'msg': '导航进行中，不能同时手动转'})
                            return
                    try:
                        deg = float(q.get('deg', ['0'])[0])
                    except Exception as e:
                        self._json({'ok': 0, 'msg': '参数错误: %s' % e}); return
                    deg = max(-720.0, min(720.0, deg))
                    node.rot_pub.publish(Float32(data=deg))
                    self._json({'ok': 1, 'deg': deg})
                    return

                if u.path == '/cmd':
                    c = q.get('c', [''])[0]
                    if (not node.drive_enabled) and c in ('spinleft', 'spinright'):
                        self._json({'ok': 0, 'msg': '导航模式下手动驾驶已禁用'})
                        return
                    if c == 'stop':
                        node.rot_pub.publish(Float32(data=0.0))
                    with node.lock:
                        if c == 'stop':
                            st['v'] = st['h'] = st['pivot'] = 0
                        elif c == 'spinleft':
                            st['v'] = st['h'] = 0; st['pivot'] = 1
                        elif c == 'spinright':
                            st['v'] = st['h'] = 0; st['pivot'] = -1
                        elif c == 'up':
                            st['speed'] = min(20, st['speed'] + 1)
                        elif c == 'down':
                            st['speed'] = max(3, st['speed'] - 1)
                        st['last'] = time.time()
                    self._json({'ok': 1, 'speed': st['speed']})
                    return

                self.send_error(404)

        self.httpd = ThreadingHTTPServer(('0.0.0.0', self.port), Handler)
        self.httpd.serve_forever()


def main(args=None):
    rclpy.init(args=args)
    node = WebControl()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
