#!/usr/bin/env python3
"""
group_web.py —— D1 机器人群控网页

流程：先扫描局域网中所有在线机器人，勾选后再决定是否发布命令（站立/蹲下/平地行走）。

原理:
    机器人是 ROS2 节点，话题 /<ns>/command/user_command (ddt_msgs/UserCommand)。
    "扫描局域网" = 查 ROS 图（DDS/rmw_zenoh 的发现本就跨局域网），列出所有
    以 /command/user_command 结尾、类型为 ddt_msgs/msg/UserCommand 的话题。

依赖: ROS2 (rclpy) + ddt_msgs   （与 dance/d1_dancer.py 同环境）

用法:
    python3 group_web.py                 # 默认 0.0.0.0:8080
    python3 group_web.py --port 8090
    然后浏览器打开 http://<本机IP>:8080
"""

import argparse
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import rclpy
from rclpy.node import Node
from ddt_msgs.msg import UserCommand
from std_msgs.msg import String


FSM_STAND = "transform_up"
FSM_SIT = "transform_down"
FSM_WALK = "loco"   # 平地行走/移动模式（带 twist.linear 速度）
TOPIC_SUFFIX = "/command/user_command"
MSG_TYPE = "ddt_msgs/msg/UserCommand"
HEARTBEAT_TOPIC = "/group_ctrl/heartbeat"
OFFLINE_AFTER = 5.0  # 超过这么多秒没心跳视为离线


def euler_to_quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    w = cr * cp * cy + sr * sp * sy
    return x, y, z, w


class RobotHub(Node):
    """常驻节点：负责扫描 ROS 图发现机器人 + 按需发布命令。"""

    def __init__(self):
        super().__init__("group_web_hub")
        self._pubs = {}           # topic -> publisher
        self._lock = threading.Lock()
        self._beats = {}          # namespace -> {host, cmd_topic, t}
        self.create_subscription(String, HEARTBEAT_TOPIC, self._on_beat, 10)

    def _on_beat(self, msg):
        try:
            d = json.loads(msg.data)
            ns = d.get("namespace", "").strip("/")
            if ns:
                d["t"] = time.time()  # 以主机收到时刻为准，避免跨机时钟不一致
                self._beats[ns] = d
        except Exception:
            pass

    def scan(self):
        """返回在线机器人列表。合并两种来源：
        1) ROS 图里订阅/发布了 /<ns>/command/user_command 的机器人（不需从机代理）
        2) 从机心跳代理 group_agent.py 广播的心跳（提供主机名/在线状态）
        """
        now = time.time()
        merged = {}   # ns -> item

        # 来源1：ROS 图
        for name, types in self.get_topic_names_and_types():
            if name.endswith(TOPIC_SUFFIX) and MSG_TYPE in types:
                ns = name[: -len(TOPIC_SUFFIX)].strip("/")
                merged[ns] = {"namespace": ns, "topic": name,
                              "host": "", "online": True, "source": "ros_graph"}

        # 来源2：心跳（覆盖/补充主机名与在线状态）
        for ns, d in self._beats.items():
            age = now - d.get("t", 0)
            online = age <= OFFLINE_AFTER
            item = merged.get(ns, {"namespace": ns,
                                   "topic": d.get("cmd_topic", f"/{ns}{TOPIC_SUFFIX}")})
            item["host"] = d.get("host", "")
            item["online"] = online
            item["age"] = round(age, 1)
            item["source"] = "heartbeat" if ns not in merged else "both"
            merged[ns] = item

        found = list(merged.values())
        found.sort(key=lambda x: x["namespace"])
        return found

    def _pub_for(self, topic):
        with self._lock:
            if topic not in self._pubs:
                self._pubs[topic] = self.create_publisher(UserCommand, topic, 10)
            return self._pubs[topic]

    def _msg(self, fsm_mode, vx=0.0, vy=0.0, wz=0.0):
        m = UserCommand()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "base_link"
        m.fsm_mode = fsm_mode
        qx, qy, qz, qw = euler_to_quaternion(0.0, 0.0, 0.0)
        m.pose.orientation.x = qx
        m.pose.orientation.y = qy
        m.pose.orientation.z = qz
        m.pose.orientation.w = qw
        m.twist.linear.x = float(vx)
        m.twist.linear.y = float(vy)
        m.twist.angular.z = float(wz)
        return m

    def _publish(self, topics, msg, repeat=1, rate=20.0):
        period = 1.0 / rate if rate > 0 else 0.05
        for _ in range(max(1, repeat)):
            for t in topics:
                self._pub_for(t).publish(msg)
            if repeat > 1:
                time.sleep(period)

    def command(self, namespaces, action, vx=0.3, vy=0.0, wz=0.0,
                distance=0.0, duration=0.0, rate=20.0):
        """对选中的命名空间群发命令，返回结果说明。"""
        topics = [f"/{ns.strip('/')}{TOPIC_SUFFIX}" for ns in namespaces]
        if not topics:
            return {"ok": False, "msg": "未选择任何机器人"}

        if action == "stand":
            self._publish(topics, self._msg(FSM_STAND), repeat=10, rate=rate)
            return {"ok": True, "msg": f"已群发 站立(transform_up) -> {len(topics)} 台"}
        if action == "sit":
            self._publish(topics, self._msg(FSM_SIT), repeat=10, rate=rate)
            return {"ok": True, "msg": f"已群发 蹲下(transform_down) -> {len(topics)} 台"}
        if action == "walk":
            # 先零速 loco 激活底盘
            self._publish(topics, self._msg(FSM_WALK, 0.0, 0.0, 0.0), repeat=5, rate=rate)
            # 距离 -> 时长（开环估算）
            if distance and distance > 0 and (not duration or duration <= 0):
                speed = math.hypot(vx, vy)
                if speed > 1e-6:
                    duration = distance / speed
            if duration and duration > 0:
                n = max(1, int(duration * rate))
                self._publish(topics, self._msg(FSM_WALK, vx, vy, wz), repeat=n, rate=rate)
                self._publish(topics, self._msg(FSM_WALK, 0.0, 0.0, 0.0), repeat=5, rate=rate)
                return {"ok": True,
                        "msg": f"已群发 平地行走 {duration:.1f}s (vx={vx},vy={vy},wz={wz}) 后停止 -> {len(topics)} 台"}
            # 不给距离/时长：只切 loco 原地不动
            self._publish(topics, self._msg(FSM_WALK, 0.0, 0.0, 0.0), repeat=10, rate=rate)
            return {"ok": True, "msg": f"已切平地模式(loco)原地待命 -> {len(topics)} 台"}
        if action == "stop":
            self._publish(topics, self._msg(FSM_WALK, 0.0, 0.0, 0.0), repeat=10, rate=rate)
            return {"ok": True, "msg": f"已群发 停止(零速) -> {len(topics)} 台"}
        return {"ok": False, "msg": f"未知动作: {action}"}


HUB = None  # 全局节点，main 里初始化


PAGE_HTML = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>D1 机器人群控</title>
<style>
  :root{--bg:#0f1115;--card:#1a1e26;--fg:#e6e8ee;--mut:#8b93a5;--acc:#4c8bf5;--ok:#2ecc71;--warn:#e67e22;--danger:#e74c3c;}
  *{box-sizing:border-box}
  body{margin:0;background:var(--bg);color:var(--fg);font-family:system-ui,Segoe UI,Roboto,Arial,sans-serif}
  header{padding:16px 20px;border-bottom:1px solid #262b36;display:flex;align-items:center;gap:12px}
  h1{font-size:18px;margin:0}
  .wrap{max-width:900px;margin:0 auto;padding:20px}
  .card{background:var(--card);border:1px solid #262b36;border-radius:12px;padding:16px;margin-bottom:16px}
  button{cursor:pointer;border:none;border-radius:8px;padding:10px 16px;font-size:14px;color:#fff;background:#333a48}
  button.acc{background:var(--acc)} button.ok{background:var(--ok)} button.warn{background:var(--warn)} button.danger{background:var(--danger)}
  button:disabled{opacity:.5;cursor:not-allowed}
  .row{display:flex;flex-wrap:wrap;gap:10px;align-items:center}
  .robot{display:flex;align-items:center;gap:10px;padding:10px 12px;border:1px solid #2c323e;border-radius:8px;margin-bottom:8px}
  .robot input{width:18px;height:18px}
  .dot{width:10px;height:10px;border-radius:50%;background:var(--ok);box-shadow:0 0 8px var(--ok)}
  .dot.off{background:#555;box-shadow:none}
  .mut{color:var(--mut);font-size:13px}
  label{font-size:14px}
  input[type=number]{width:90px;background:#0f1319;border:1px solid #2c323e;color:var(--fg);border-radius:6px;padding:6px 8px}
  #log{white-space:pre-wrap;font-family:ui-monospace,Consolas,monospace;font-size:12px;color:var(--mut);max-height:180px;overflow:auto}
  .pill{font-size:12px;padding:2px 8px;border-radius:999px;background:#222834;color:var(--mut)}
</style>
</head>
<body>
<header><h1>🤖 D1 机器人群控</h1><span class="pill" id="count">未扫描</span></header>
<div class="wrap">

  <div class="card">
    <div class="row" style="justify-content:space-between">
      <strong>① 扫描局域网在线机器人</strong>
      <div class="row">
        <button class="acc" id="btnScan">🔍 扫描</button>
        <label class="mut"><input type="checkbox" id="autoScan"> 自动刷新(3s)</label>
      </div>
    </div>
    <div id="robots" style="margin-top:12px"><div class="mut">点“扫描”发现机器人…</div></div>
    <div class="row" style="margin-top:8px">
      <button id="selAll">全选</button>
      <button id="selNone">全不选</button>
    </div>
  </div>

  <div class="card">
    <strong>② 选择动作并发布</strong>
    <div class="row" style="margin-top:12px">
      <button class="ok" data-act="stand">🧍 站立</button>
      <button class="warn" data-act="sit">🪑 蹲下</button>
      <button class="danger" data-act="stop">⏹ 停止</button>
    </div>
    <div style="margin-top:16px;border-top:1px solid #262b36;padding-top:12px">
      <div class="row">
        <strong>🚶 平地行走(loco)</strong>
      </div>
      <div class="row" style="margin-top:10px">
        <label>前进 vx <input type="number" id="vx" value="0.3" step="0.1"></label>
        <label>横移 vy <input type="number" id="vy" value="0" step="0.1"></label>
        <label>转向 wz <input type="number" id="wz" value="0" step="0.1"></label>
        <label>距离(m) <input type="number" id="distance" value="0" step="0.5"></label>
        <label>或时长(s) <input type="number" id="duration" value="0" step="1"></label>
        <button class="acc" data-act="walk">发布行走</button>
      </div>
      <div class="mut" style="margin-top:8px">距离/时长都留 0 = 只切平地模式原地不动；填其一 = 走完后自动停。</div>
    </div>
  </div>

  <div class="card">
    <strong>日志</strong>
    <div id="log" style="margin-top:8px"></div>
  </div>
</div>

<script>
let robots = [];
const $ = s => document.querySelector(s);
function log(t){ const el=$('#log'); el.textContent = '['+new Date().toLocaleTimeString()+'] '+t+'\\n'+el.textContent; }

function render(){
  const box = $('#robots'); box.innerHTML='';
  $('#count').textContent = robots.length ? (robots.length+' 台在线') : '未发现';
  if(!robots.length){ box.innerHTML='<div class="mut">未发现在线机器人（确认机器人已上电、与本机同网段、ROS_DOMAIN_ID 一致）</div>'; return; }
  robots.forEach((r,i)=>{
    const d=document.createElement('div'); d.className='robot';
    const on = r.online !== false;
    const host = r.host ? `<span class="mut">@${r.host}</span>` : '';
    const src = r.source==='heartbeat'? '心跳' : (r.source==='both'?'图+心跳':'ROS图');
    d.innerHTML = `<input type="checkbox" data-i="${i}" ${r._sel?'checked':''}>
      <span class="dot ${on?'':'off'}"></span><strong>${r.namespace}</strong> ${host}
      <span class="pill">${on?'在线':'离线'} · ${src}</span>
      <span class="mut" style="margin-left:auto">${r.topic}</span>`;
    d.querySelector('input').onchange = e => robots[i]._sel = e.target.checked;
    box.appendChild(d);
  });
}

async function scan(){
  try{
    const res = await fetch('/api/scan'); const j = await res.json();
    const prev = {}; robots.forEach(r=>prev[r.namespace]=r._sel);
    robots = j.items.map(r=>({...r, _sel: prev[r.namespace] !== undefined ? prev[r.namespace] : true}));
    render(); log('扫描到 '+robots.length+' 台');
  }catch(e){ log('扫描失败: '+e); }
}

function selected(){ return robots.filter(r=>r._sel).map(r=>r.namespace); }

async function publish(action){
  const ns = selected();
  if(!ns.length){ log('⚠ 未勾选任何机器人'); return; }
  const body = { namespaces: ns, action,
    vx:+$('#vx').value, vy:+$('#vy').value, wz:+$('#wz').value,
    distance:+$('#distance').value, duration:+$('#duration').value };
  log('发布 '+action+' -> ['+ns.join(', ')+'] …');
  try{
    const res = await fetch('/api/publish',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
    const j = await res.json(); log((j.ok?'✅ ':'❌ ')+j.msg);
  }catch(e){ log('发布失败: '+e); }
}

$('#btnScan').onclick = scan;
$('#selAll').onclick = ()=>{robots.forEach(r=>r._sel=true);render();};
$('#selNone').onclick = ()=>{robots.forEach(r=>r._sel=false);render();};
document.querySelectorAll('button[data-act]').forEach(b=> b.onclick=()=>publish(b.dataset.act));
let timer=null;
$('#autoScan').onchange = e =>{ if(e.target.checked){ timer=setInterval(scan,3000);} else { clearInterval(timer);} };
scan();
</script>
</body>
</html>"""


class Handler(BaseHTTPRequestHandler):
    server_version = "GroupWeb/1.0"

    def log_message(self, *a):
        pass

    def _send_json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self):
        length = int(self.headers.get("Content-Length", 0))
        if length <= 0:
            return {}
        try:
            return json.loads(self.rfile.read(length).decode("utf-8"))
        except Exception:
            return {}

    def do_GET(self):
        path = urlparse(self.path).path
        if path in ("/", "/index.html"):
            body = PAGE_HTML.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif path == "/api/scan":
            self._send_json({"items": HUB.scan()})
        else:
            self._send_json({"error": "not found"}, 404)

    def do_POST(self):
        path = urlparse(self.path).path
        if path == "/api/publish":
            d = self._read_json()
            try:
                res = HUB.command(
                    namespaces=d.get("namespaces", []),
                    action=d.get("action", ""),
                    vx=float(d.get("vx", 0.3)), vy=float(d.get("vy", 0.0)),
                    wz=float(d.get("wz", 0.0)),
                    distance=float(d.get("distance", 0.0)),
                    duration=float(d.get("duration", 0.0)))
                self._send_json(res)
            except Exception as e:
                self._send_json({"ok": False, "msg": f"发布异常: {e}"}, 500)
        else:
            self._send_json({"error": "not found"}, 404)


def main():
    ap = argparse.ArgumentParser(description="D1 机器人群控网页")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8080)
    args = ap.parse_args()

    global HUB
    rclpy.init()
    HUB = RobotHub()
    # 后台 spin，保证 ROS 图发现持续更新
    spin_thread = threading.Thread(
        target=lambda: rclpy.spin(HUB), daemon=True)
    spin_thread.start()

    httpd = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"群控网页已启动: http://{args.host}:{args.port}  (Ctrl+C 退出)")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.shutdown()
        HUB.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
