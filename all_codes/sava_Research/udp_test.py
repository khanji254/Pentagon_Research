#!/usr/bin/env python3
"""
MAKINI TCP Dashboard – Python Edition
Connects to ESP TCP server, serves a web dashboard on localhost:8080
"""

import socket
import threading
import json
import time
from http.server import HTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse
import webbrowser
import sys

# ---------------------------------------------------------------------------
# CONFIGURATION
# ---------------------------------------------------------------------------
ESP_IP = "192.168.1.172"          # ← change to your ESP IP (or pass as argument)
ESP_PORT = 9999
HTTP_PORT = 8080

# ---------------------------------------------------------------------------
# GLOBAL STATE (shared between TCP thread and HTTP handler)
# ---------------------------------------------------------------------------
latest_telemetry = {
    "t": 0, "p": 0, "d": 655, "m": 0,
    "connected": False, "timestamp": 0
}
tcp_socket = None
data_lock = threading.Lock()

# ---------------------------------------------------------------------------
# TCP CLIENT THREAD
# ---------------------------------------------------------------------------
def tcp_receiver():
    global tcp_socket, latest_telemetry
    while True:
        try:
            tcp_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            tcp_socket.connect((ESP_IP, ESP_PORT))
            print(f"[TCP] Connected to {ESP_IP}:{ESP_PORT}")
            with data_lock:
                latest_telemetry["connected"] = True
            buf = ""
            while True:
                data = tcp_socket.recv(4096)
                if not data:
                    break
                buf += data.decode()
                while '\n' in buf:
                    line, buf = buf.split('\n', 1)
                    line = line.strip()
                    if line.startswith('{'):
                        try:
                            tele = json.loads(line)
                            with data_lock:
                                latest_telemetry.update(tele)
                                latest_telemetry["timestamp"] = time.time()
                        except:
                            pass
        except Exception as e:
            print(f"[TCP] Connection error: {e}")
        finally:
            with data_lock:
                latest_telemetry["connected"] = False
            if tcp_socket:
                tcp_socket.close()
            tcp_socket = None
            print("[TCP] Disconnected, retrying in 3 seconds...")
            time.sleep(3)

# ---------------------------------------------------------------------------
# HTTP REQUEST HANDLER
# ---------------------------------------------------------------------------
class DashboardHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path == '/' or parsed.path == '/dashboard':
            self.send_response(200)
            self.send_header("Content-type", "text/html")
            self.end_headers()
            self.wfile.write(DASHBOARD_HTML.encode())
        elif parsed.path == '/data':
            self.send_response(200)
            self.send_header("Content-type", "application/json")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            with data_lock:
                resp = json.dumps(latest_telemetry)
            self.wfile.write(resp.encode())
        elif parsed.path == '/status':
            self.send_response(200)
            self.send_header("Content-type", "application/json")
            self.end_headers()
            status = {
                "esp_connected": latest_telemetry["connected"],
                "esp_ip": ESP_IP,
                "esp_port": ESP_PORT,
                "http_port": HTTP_PORT
            }
            self.wfile.write(json.dumps(status).encode())
        else:
            self.send_response(404)
            self.end_headers()

    def do_POST(self):
        if self.path == '/cmd':
            content_length = int(self.headers['Content-Length'])
            body = self.rfile.read(content_length).decode()
            print(f"[CMD] Received: {body}")
            if tcp_socket:
                try:
                    tcp_socket.sendall((body.strip() + '\n').encode())
                    self.send_response(200)
                    self.end_headers()
                    self.wfile.write(b'OK')
                except:
                    self.send_response(500)
                    self.end_headers()
                    self.wfile.write(b'TCP send failed')
            else:
                self.send_response(503)
                self.end_headers()
                self.wfile.write(b'ESP not connected')
        else:
            self.send_response(404)
            self.end_headers()

    def log_message(self, format, *args):
        pass  # suppress logs

# ---------------------------------------------------------------------------
# DASHBOARD HTML (inline, dark themed)
# ---------------------------------------------------------------------------
DASHBOARD_HTML = """
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>MAKINI Dashboard</title>
<style>
:root {
  --bg: #0b0f14; --card: #141b22; --border: #2a3440;
  --text: #e0e4e8; --text2: #8899aa;
  --blue: #2196f3; --green: #4caf50; --red: #f44336; --yellow: #ff9800;
}
* { margin:0; padding:0; box-sizing:border-box; }
body { font-family: 'Segoe UI', Roboto, sans-serif; background: var(--bg); color: var(--text); min-height:100vh; }
.header { background: linear-gradient(180deg, #1a2332, #141b22); border-bottom:2px solid var(--blue); padding:12px 24px; display:flex; align-items:center; justify-content:space-between; }
.title { font-size:20px; font-weight:700; } .title span { color: var(--blue); }
.status { padding:6px 16px; border-radius:20px; font-size:12px; font-weight:600; }
.conn { background:rgba(76,175,80,0.15); border:1px solid rgba(76,175,80,0.4); color:var(--green); }
.disconn { background:rgba(244,67,54,0.15); border:1px solid rgba(244,67,54,0.4); color:var(--red); }
.grid { display:grid; grid-template-columns:repeat(auto-fit, minmax(280px,1fr)); gap:14px; padding:16px; max-width:1200px; margin:auto; }
.card { background:var(--card); border:1px solid var(--border); border-radius:10px; padding:16px; }
.card h3 { color:var(--text2); font-size:12px; text-transform:uppercase; letter-spacing:1px; margin-bottom:12px; padding-bottom:8px; border-bottom:1px solid var(--border); }
.row { display:flex; justify-content:space-between; padding:6px 0; border-bottom:1px solid rgba(255,255,255,0.03); }
.label { color:var(--text2); font-size:13px; }
.value { font-weight:600; font-family:monospace; }
.vg { color:var(--green); } .vr { color:var(--red); } .vy { color:var(--yellow); } .vb { color:var(--blue); }
.gauge { width:130px; height:130px; position:relative; margin:0 auto; }
.gauge svg { transform:rotate(-90deg); }
.gauge-bg { fill:none; stroke:var(--border); stroke-width:10; }
.gauge-fill { fill:none; stroke-width:10; stroke-linecap:round; transition:stroke-dashoffset 0.3s; }
.gauge-center { position:absolute; top:50%; left:50%; transform:translate(-50%,-50%); text-align:center; }
.gauge-val { font-size:28px; font-weight:700; font-family:monospace; }
.gauge-unit { font-size:10px; color:var(--text2); }
.btn { padding:10px 18px; border:2px solid var(--border); border-radius:8px; background:var(--card); color:var(--text); font-size:13px; font-weight:600; cursor:pointer; margin:4px; transition:all 0.2s; }
.btn:hover { border-color:var(--blue); background:rgba(33,150,243,0.1); }
.btn-estop { border-color:var(--red); color:var(--red); background:rgba(244,67,54,0.15); }
.btn-estop:hover { background:rgba(244,67,54,0.3); }
.btn-clear { border-color:var(--green); color:var(--green); }
.btn-preset { min-width:60px; }
.slider { width:100%; margin:10px 0; }
.preset-grid { display:flex; flex-wrap:wrap; gap:6px; justify-content:center; }
.badge { display:inline-block; padding:3px 10px; border-radius:12px; font-size:11px; font-weight:600; }
.badge-ok { background:rgba(76,175,80,0.15); color:var(--green); border:1px solid rgba(76,175,80,0.4); }
.badge-warn { background:rgba(255,152,0,0.15); color:var(--yellow); border:1px solid rgba(255,152,0,0.4); }
.badge-err { background:rgba(244,67,54,0.15); color:var(--red); border:1px solid rgba(244,67,54,0.4); }
</style>
</head>
<body>
<div class="header">
  <div class="title">MAKINI <span>Dashboard</span></div>
  <div id="connStatus" class="status disconn">● Disconnected</div>
</div>
<div class="grid">
  <div class="card">
    <h3>Throttle</h3>
    <div class="gauge">
      <svg width="130" height="130" viewBox="0 0 130 130">
        <circle class="gauge-bg" cx="65" cy="65" r="56"/>
        <circle id="gaugeFill" class="gauge-fill" cx="65" cy="65" r="56" stroke="#4caf50" stroke-dasharray="351.86" stroke-dashoffset="351.86"/>
      </svg>
      <div class="gauge-center">
        <div id="throttlePct" class="gauge-val" style="color:#4caf50">0</div>
        <div class="gauge-unit">% Throttle</div>
      </div>
    </div>
    <div class="row"><span class="label">Raw ADC</span><span id="rawVal" class="value">0</span></div>
    <div class="row"><span class="label">DAC Steps</span><span id="dacVal" class="value vb">655</span></div>
    <div class="row"><span class="label">Mode</span><span id="modeVal" class="value vy">ATTACH</span></div>
  </div>
  <div class="card">
    <h3>Controls</h3>
    <div style="margin-bottom:10px;">
      <input type="range" id="throttleSlider" min="0" max="100" value="0" class="slider" oninput="updateSlider(this.value)">
      <div style="display:flex; justify-content:space-between; font-size:10px; color:var(--text2);">
        <span>0%</span><span>50%</span><span>100%</span>
      </div>
      <div class="preset-grid">
        <button class="btn btn-preset" onclick="sendPreset(10)">10%</button>
        <button class="btn btn-preset" onclick="sendPreset(25)">25%</button>
        <button class="btn btn-preset" onclick="sendPreset(50)">50%</button>
        <button class="btn btn-preset" onclick="sendPreset(75)">75%</button>
      </div>
    </div>
    <button class="btn btn-estop" onclick="sendCmd('{\"cmd\":\"estop\"}')">⚠ E‑STOP</button>
    <button class="btn btn-clear" onclick="sendCmd('{\"cmd\":\"clear\"}')">✓ Clear</button>
    <div class="row" style="margin-top:8px;"><span class="label">E‑Stop</span><span id="estopVal" class="value vg">CLEAR</span></div>
    <div class="row"><span class="label">Connection</span><span id="connVal" class="badge badge-err">OFFLINE</span></div>
  </div>
  <div class="card">
    <h3>Telemetry Raw</h3>
    <pre id="rawJson" style="font-size:11px; color:var(--text2); max-height:200px; overflow:auto;"></pre>
  </div>
</div>
<script>
const C = 2 * Math.PI * 56; // ~351.86
function updateDashboard(data) {
  document.getElementById('connStatus').className = data.connected ? 'status conn' : 'status disconn';
  document.getElementById('connStatus').innerHTML = data.connected ? '● Connected' : '● Disconnected';
  document.getElementById('connVal').textContent = data.connected ? 'ONLINE' : 'OFFLINE';
  document.getElementById('connVal').className = data.connected ? 'badge badge-ok' : 'badge badge-err';

  let pct = data.p || 0;
  document.getElementById('throttlePct').textContent = pct;
  let offset = C - (pct/100) * C;
  document.getElementById('gaugeFill').setAttribute('stroke-dashoffset', offset);
  let col = pct>75 ? '#f44336' : pct>50 ? '#ff9800' : '#4caf50';
  document.getElementById('gaugeFill').setAttribute('stroke', col);
  document.getElementById('throttlePct').style.color = col;

  document.getElementById('rawVal').textContent = data.t || 0;
  document.getElementById('dacVal').textContent = data.d || 655;
  document.getElementById('modeVal').textContent = data.m==1 ? 'TILLER' : 'ATTACH';
  document.getElementById('estopVal').textContent = (data.d==655 && data.p==0 && data.connected) ? '⚠ ACTIVE?' : 'CLEAR';
  document.getElementById('rawJson').textContent = JSON.stringify(data, null, 2);
}

function sendCmd(body) {
  fetch('/cmd', {method:'POST', body:body}).catch(e=>console.error(e));
}
function sendPreset(pct) {
  let dac = Math.round(655 + (pct/100)*(3440-655));
  sendCmd('{"cmd":"preset","dac":'+dac+'}');
}
function updateSlider(val) {
  // not sending continuously, only when preset clicked or slider released?
}
// Poll every 200ms
setInterval(async ()=>{
  try {
    let resp = await fetch('/data');
    let data = await resp.json();
    updateDashboard(data);
  } catch(e) {}
}, 200);
</script>
</body>
</html>
"""

# ---------------------------------------------------------------------------
# MAIN
# ---------------------------------------------------------------------------
def main():
    global ESP_IP
    if len(sys.argv) > 1:
        ESP_IP = sys.argv[1]
    else:
        print(f"Using default ESP IP: {ESP_IP}")
        print("To change: python makini_dashboard.py <ESP_IP>")
    # Start TCP thread
    tcp_thread = threading.Thread(target=tcp_receiver, daemon=True)
    tcp_thread.start()

    # Start HTTP server
    httpd = HTTPServer(('', HTTP_PORT), DashboardHandler)
    print(f"Dashboard available at http://localhost:{HTTP_PORT}")
    webbrowser.open(f"http://localhost:{HTTP_PORT}")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        httpd.shutdown()
        print("Shutting down.")

if __name__ == '__main__':
    main()