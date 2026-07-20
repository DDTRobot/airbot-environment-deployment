#!/usr/bin/env python3
"""
group_web_zenoh.py —— D1 机器人群控网页（纯 zenoh 版，不依赖 ROS）

适用场景:
    各机器人 ROS_DOMAIN_ID 不同、ROS 图互相隔离，主机查 ROS 图扫不到。
    改用 zenoh：主机只装 zenoh（无需 ROS），通过 zenoh 发现从机、发命令。
    每台从机需运行 group_agent_zenoh.py（它负责 zenoh<->本地 ROS 的桥接）。

流程: 打开网页 -> 从机通过 zenoh 心跳自动出现 -> 勾选 -> 发布命令。

zenoh key 约定（与 group_agent_zenoh.py 对应）:
    心跳(订阅): group_ctrl/hb/*
    命令(发布): group_ctrl/cmd/<ns>   或   group_ctrl/cmd/all

依赖: eclipse-zenoh   （主机只需要这个，不需要 ROS）

用法:
    python3 group_web_zenoh.py                       # 0.0.0.0:8080
    python3 group_web_zenoh.py --port 8090 --connect tcp/192.168.1.10:7447
    浏览器打开 http://<主机IP>:8080
"""

import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

try:
    import zenoh
except ImportError:
    raise SystemExit("缺少 zenoh：pip install eclipse-zenoh")


OFFLINE_AFTER = 5.0   # 超过这么多秒没心跳视为离线


def payload_bytes(sample):
    p = sample.payload
    for attr in ("to_bytes", "get_payload"):
        if hasattr(p, attr):
            try:
                return getattr(p, attr)()
            except Exception:
                pass
    try:
        return bytes(p)
    except Exception:
        return str(p).encode("utf-8")


class ZenohHub:
    """主机端 zenoh 会话：订阅心跳发现从机 + 发布群控命令。"""

    def __init__(self, connect=None):
        conf = zenoh.Config()
        if connect:
            conf.insert_json5("connect/endpoints", json.dumps([connect]))
        self.session = zenoh.open(conf)
        self._beats = {}       # ns -> {host, cmd_topic, t}
        self._lock = threading.Lock()
        self._sub = self.session.declare_subscriber("group_ctrl/hb/*", self._on_beat)

    def _on_beat(self, sample):
        try:
            d = json.loads(payload_bytes(sample).decode("utf-8"))
            ns = d.get("namespace", "").strip("/")
            if ns:
                d["t"] = time.time()   # 以主机收到时刻为准
                with self._lock:
                    self._beats[ns] = d
        except Exception:
            pass

    def scan(self):
        now = time.time()
        out = []
        with self._lock:
            items = list(self._beats.items())
        for ns, d in items:
            age = now - d.get("t", 0)
            out.append({
                "namespace": ns,
                "host": d.get("host", ""),
                "topic": d.get("cmd_topic", f"/{ns}/command/user_command"),
                "online": age <= OFFLINE_AFTER,
                "age": round(age, 1),
                "source": "heartbeat",
            })
        out.sort(key=lambda x: x["namespace"])
        return out

    def command(self, namespaces, action, **params):
        if not namespaces:
            return {"ok": False, "msg": "未选择任何机器人"}
        cmd = {"action": action, **params}
        payload = json.dumps(cmd).encode("utf-8")
        for ns in namespaces:
            self.session.put(f"group_ctrl/cmd/{ns.strip('/')}", payload)
        label = {"stand": "站立", "sit": "蹲下", "stop": "停止", "walk": "平地行走"}.get(action, action)
        return {"ok": True, "msg": f"已通过 zenoh 群发 {label} -> {len(namespaces)} 台"}

    def close(self):
        try:
            self._sub.undeclare()
        except Exception:
            pass
        self.session.close()


HUB = None


PAGE_HTML = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>D1 机器人群控 (zenoh)</title>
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
<header><h1>🤖 D1 机器人群控 <span class="mut">(zenoh)</span></h1><span class="pill" id="count">未发现</span></header>
<div class="wrap">

  <div class="card">
    <div class="row" style="justify-content:space-between">
      <strong>① 局域网在线机器人（zenoh 自动发现）</strong>
      <label class="mut"><input type="checkbox" id="autoScan" checked> 自动刷新(2s)</label>
    </div>
    <div id="robots" style="margin-top:12px"><div class="mut">等待从机 zenoh 心跳…</div></div>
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
      <div class="row"><strong>🚶 平地行走(loco)</strong></div>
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

  <div class="card"><strong>日志</strong><div id="log" style="margin-top:8px"></div></div>
</div>

<script>
let robots = [];
const $ = s => document.querySelector(s);
function log(t){ const el=$('#log'); el.textContent='['+new Date().toLocaleTimeString()+'] '+t+'\\n'+el.textContent; }

function render(){
  const box=$('#robots'); box.innerHTML='';
  const on = robots.filter(r=>r.online!==false).length;
  $('#count').textContent = robots.length ? (on+' 在线 / '+robots.length+' 总数') : '未发现';
  if(!robots.length){ box.innerHTML='<div class="mut">未发现机器人（确认从机已运行 group_agent_zenoh.py，且与主机 zenoh 互通）</div>'; return; }
  robots.forEach((r,i)=>{
    const d=document.createElement('div'); d.className='robot';
    const online=r.online!==false;
    const host=r.host?`<span class="mut">@${r.host}</span>`:'';
    d.innerHTML=`<input type="checkbox" data-i="${i}" ${r._sel?'checked':''}>
      <span class="dot ${online?'':'off'}"></span><strong>${r.namespace}</strong> ${host}
      <span class="pill">${online?'在线':'离线 '+r.age+'s'}</span>
      <span class="mut" style="margin-left:auto">${r.topic}</span>`;
    d.querySelector('input').onchange=e=>robots[i]._sel=e.target.checked;
    box.appendChild(d);
  });
}

async function scan(){
  try{
    const j=await (await fetch('/api/scan')).json();
    const prev={}; robots.forEach(r=>prev[r.namespace]=r._sel);
    robots=j.items.map(r=>({...r,_sel: prev[r.namespace]!==undefined?prev[r.namespace]:true}));
    render();
  }catch(e){ log('扫描失败: '+e); }
}
function selected(){ return robots.filter(r=>r._sel).map(r=>r.namespace); }

async function publish(action){
  const ns=selected();
  if(!ns.length){ log('⚠ 未勾选任何机器人'); return; }
  const body={namespaces:ns,action,vx:+$('#vx').value,vy:+$('#vy').value,wz:+$('#wz').value,
    distance:+$('#distance').value,duration:+$('#duration').value};
  log('发布 '+action+' -> ['+ns.join(', ')+'] …');
  try{
    const j=await (await fetch('/api/publish',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)})).json();
    log((j.ok?'✅ ':'❌ ')+j.msg);
  }catch(e){ log('发布失败: '+e); }
}

$('#selAll').onclick=()=>{robots.forEach(r=>r._sel=true);render();};
$('#selNone').onclick=()=>{robots.forEach(r=>r._sel=false);render();};
document.querySelectorAll('button[data-act]').forEach(b=>b.onclick=()=>publish(b.dataset.act));
let timer=setInterval(scan,2000);
$('#autoScan').onchange=e=>{ if(e.target.checked){timer=setInterval(scan,2000);} else {clearInterval(timer);} };
scan();
</script>
</body>
</html>"""


class Handler(BaseHTTPRequestHandler):
    server_version = "GroupWebZenoh/1.0"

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
        if urlparse(self.path).path == "/api/publish":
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
    ap = argparse.ArgumentParser(description="D1 机器人群控网页（纯 zenoh）")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--connect", default=None,
                    help="zenoh 路由器 endpoint，如 tcp/192.168.1.10:7447")
    args = ap.parse_args()

    global HUB
    HUB = ZenohHub(connect=args.connect)
    httpd = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"群控网页(zenoh)已启动: http://{args.host}:{args.port}  (Ctrl+C 退出)")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.shutdown()
        HUB.close()


if __name__ == "__main__":
    main()
