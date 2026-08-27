#!/usr/bin/env python3
"""
RS485 relay debug dashboard.

Connects to the ESP's TCP server, decodes each Modbus-ASCII frame's
envelope (address / function / byte count / LRC), and serves a live
status page on localhost so you can SEE what the relay is doing instead
of squinting at a scrolling terminal.

Directly useful for the "stream is alive for a few seconds then stops"
class of bug: the dashboard shows connection status, time-since-last-
frame, frames/sec, and a running count of LRC checksum failures, so a
stall or corrupted data shows up immediately instead of just... silence.

Usage:
    python3 dashboard_server.py [ESP_IP] [ESP_PORT]

Then open http://localhost:8080 in a browser.
"""

import socket
import threading
import time
import sys
from collections import deque
from http.server import HTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse
import json
import webbrowser

# ---------------------------------------------------------------------------
# CONFIGURATION
# ---------------------------------------------------------------------------
ESP_IP = sys.argv[1] if len(sys.argv) > 1 else "192.168.1.103"
ESP_PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 9999
HTTP_PORT = 8080

MAX_LOG_LINES = 200          # how many recent frames to keep for the log view
RATE_WINDOW_SEC = 5          # window for the frames/sec calculation

# ---------------------------------------------------------------------------
# STATE (shared between the TCP thread and the HTTP handler)
# ---------------------------------------------------------------------------
state_lock = threading.Lock()
state = {
    "connected": False,
    "esp_ip": ESP_IP,
    "esp_port": ESP_PORT,
    "last_frame_time": None,       # epoch seconds
    "total_frames": 0,
    "total_bytes": 0,
    "lrc_ok": 0,
    "lrc_fail": 0,
    "last_error": None,
}
frame_log = deque(maxlen=MAX_LOG_LINES)   # each: dict, newest last
frame_timestamps = deque(maxlen=2000)     # for frames/sec calc


def decode_modbus_ascii(line: str):
    """
    Decode a Modbus-ASCII-style frame's envelope. Doesn't know the WINDCON
    register map - just validates structure and the LRC checksum, which is
    exactly what you want for "is the pipe delivering intact data" debugging.
    Returns a dict; ok=False + an 'error' key if the frame doesn't parse.
    """
    if not line.startswith(":"):
        return {"ok": False, "error": "missing leading ':'", "raw": line}

    hex_part = line[1:].strip()
    if len(hex_part) % 2 != 0 or len(hex_part) < 6:
        return {"ok": False, "error": "odd/short hex length", "raw": line}

    try:
        data = bytes.fromhex(hex_part)
    except ValueError:
        return {"ok": False, "error": "non-hex characters", "raw": line}

    if len(data) < 3:
        return {"ok": False, "error": "too short for envelope", "raw": line}

    *body, lrc_claimed = data
    lrc_computed = (0x100 - (sum(body) & 0xFF)) & 0xFF
    lrc_ok = (lrc_computed == lrc_claimed)

    addr = data[0]
    func = data[1]
    byte_count = data[2] if len(data) > 2 else None

    return {
        "ok": True,
        "raw": line,
        "addr": addr,
        "func": func,
        "byte_count": byte_count,
        "data_len": len(data) - 3 - 1,  # minus addr/func/byteCount and LRC
        "lrc_claimed": lrc_claimed,
        "lrc_computed": lrc_computed,
        "lrc_ok": lrc_ok,
    }


# ---------------------------------------------------------------------------
# TCP CLIENT THREAD
# ---------------------------------------------------------------------------
def tcp_receiver():
    while True:
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(10)
            sock.connect((ESP_IP, ESP_PORT))
            sock.settimeout(None)
            print(f"[TCP] Connected to {ESP_IP}:{ESP_PORT}")
            with state_lock:
                state["connected"] = True
                state["last_error"] = None

            buf = b""
            while True:
                data = sock.recv(4096)
                if not data:
                    raise ConnectionError("server closed the connection")
                buf += data
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    line = raw.decode(errors="replace").strip()
                    if not line:
                        continue

                    decoded = decode_modbus_ascii(line)
                    now = time.time()

                    with state_lock:
                        state["last_frame_time"] = now
                        state["total_frames"] += 1
                        state["total_bytes"] += len(raw)
                        if decoded["ok"]:
                            if decoded["lrc_ok"]:
                                state["lrc_ok"] += 1
                            else:
                                state["lrc_fail"] += 1
                        frame_log.append({"t": now, **decoded})
                        frame_timestamps.append(now)

        except Exception as e:
            print(f"[TCP] Connection error: {e}")
            with state_lock:
                state["connected"] = False
                state["last_error"] = str(e)
            try:
                sock.close()
            except Exception:
                pass
            time.sleep(3)


# ---------------------------------------------------------------------------
# HTTP HANDLER
# ---------------------------------------------------------------------------
class DashboardHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        parsed = urlparse(self.path)

        if parsed.path in ("/", "/dashboard"):
            self._send(200, "text/html", DASHBOARD_HTML.encode())

        elif parsed.path == "/data":
            now = time.time()
            with state_lock:
                snap = dict(state)
                log_snapshot = list(frame_log)[-50:]  # last 50 for the UI

            recent = [t for t in frame_timestamps if now - t <= RATE_WINDOW_SEC]
            fps = len(recent) / RATE_WINDOW_SEC if recent else 0.0

            snap["fps"] = round(fps, 1)
            snap["seconds_since_last_frame"] = (
                round(now - snap["last_frame_time"], 1)
                if snap["last_frame_time"] else None
            )
            snap["recent_frames"] = list(reversed(log_snapshot))  # newest first

            self._send(200, "application/json", json.dumps(snap).encode())

        else:
            self._send(404, "text/plain", b"Not found")

    def _send(self, code, ctype, body):
        self.send_response(code)
        self.send_header("Content-type", ctype)
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, fmt, *args):
        pass  # quiet


# ---------------------------------------------------------------------------
# DASHBOARD HTML (dark themed, polls /data)
# ---------------------------------------------------------------------------
DASHBOARD_HTML = """
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>RS485 Relay Dashboard</title>
<style>
:root {
  --bg:#0b0f14; --card:#141b22; --border:#2a3440;
  --text:#e0e4e8; --text2:#8899aa;
  --blue:#2196f3; --green:#4caf50; --red:#f44336; --yellow:#ff9800;
}
* { margin:0; padding:0; box-sizing:border-box; }
body { font-family:'Segoe UI', Roboto, sans-serif; background:var(--bg); color:var(--text); }
.header { background:linear-gradient(180deg,#1a2332,#141b22); border-bottom:2px solid var(--blue);
  padding:12px 24px; display:flex; align-items:center; justify-content:space-between; }
.title { font-size:20px; font-weight:700; } .title span { color:var(--blue); }
.status { padding:6px 16px; border-radius:20px; font-size:12px; font-weight:600; }
.conn { background:rgba(76,175,80,0.15); border:1px solid rgba(76,175,80,0.4); color:var(--green); }
.disconn { background:rgba(244,67,54,0.15); border:1px solid rgba(244,67,54,0.4); color:var(--red); }
.grid { display:grid; grid-template-columns:repeat(auto-fit,minmax(220px,1fr)); gap:14px; padding:16px; max-width:1200px; margin:auto; }
.card { background:var(--card); border:1px solid var(--border); border-radius:10px; padding:16px; }
.card h3 { color:var(--text2); font-size:12px; text-transform:uppercase; letter-spacing:1px;
  margin-bottom:12px; padding-bottom:8px; border-bottom:1px solid var(--border); }
.big { font-size:32px; font-weight:700; font-family:monospace; }
.sub { color:var(--text2); font-size:12px; margin-top:4px; }
.vg { color:var(--green); } .vr { color:var(--red); } .vy { color:var(--yellow); }
.wide { grid-column:1 / -1; }
.log { max-height:420px; overflow-y:auto; font-family:monospace; font-size:12px; }
.log-row { display:flex; gap:10px; padding:4px 6px; border-bottom:1px solid rgba(255,255,255,0.03); }
.log-row.bad { background:rgba(244,67,54,0.08); }
.log-time { color:var(--text2); width:70px; flex-shrink:0; }
.log-meta { color:var(--blue); width:170px; flex-shrink:0; }
.log-raw { color:var(--text); word-break:break-all; }
.badge { display:inline-block; padding:2px 8px; border-radius:10px; font-size:10px; font-weight:700; }
.badge-ok { background:rgba(76,175,80,0.15); color:var(--green); }
.badge-err { background:rgba(244,67,54,0.15); color:var(--red); }
</style>
</head>
<body>
<div class="header">
  <div class="title">RS485 Relay <span>Debug Dashboard</span></div>
  <div id="connStatus" class="status disconn">● Disconnected</div>
</div>
<div class="grid">
  <div class="card">
    <h3>Frames / sec</h3>
    <div id="fps" class="big vb">0.0</div>
    <div class="sub">rolling 5s window</div>
  </div>
  <div class="card">
    <h3>Time since last frame</h3>
    <div id="staleness" class="big">--</div>
    <div class="sub">rising = stream stalled</div>
  </div>
  <div class="card">
    <h3>Total frames</h3>
    <div id="totalFrames" class="big">0</div>
    <div class="sub"><span id="totalBytes">0</span> bytes</div>
  </div>
  <div class="card">
    <h3>LRC checksum</h3>
    <div id="lrc" class="big vg">0 / 0</div>
    <div class="sub">ok / failed</div>
  </div>
  <div class="card wide">
    <h3>Live frame log</h3>
    <div id="log" class="log"></div>
  </div>
</div>
<script>
function fmtStale(s) {
  if (s === null || s === undefined) return '--';
  if (s < 1) return (s*1000).toFixed(0) + ' ms';
  return s.toFixed(1) + ' s';
}

function render(d) {
  document.getElementById('connStatus').className = d.connected ? 'status conn' : 'status disconn';
  document.getElementById('connStatus').innerHTML = d.connected ? '● Connected' : '● Disconnected';

  document.getElementById('fps').textContent = d.fps.toFixed(1);

  let staleEl = document.getElementById('staleness');
  staleEl.textContent = fmtStale(d.seconds_since_last_frame);
  staleEl.className = 'big ' + (d.seconds_since_last_frame > 2 ? 'vr' : 'vg');

  document.getElementById('totalFrames').textContent = d.total_frames;
  document.getElementById('totalBytes').textContent = d.total_bytes;

  document.getElementById('lrc').innerHTML =
    '<span class="vg">' + d.lrc_ok + '</span> / <span class="vr">' + d.lrc_fail + '</span>';

  let logEl = document.getElementById('log');
  logEl.innerHTML = d.recent_frames.map(f => {
    let time = new Date(f.t * 1000).toLocaleTimeString();
    let meta = '';
    let bad = false;
    if (f.ok) {
      meta = 'addr=' + f.addr.toString(16).padStart(2,'0') +
             ' func=' + f.func.toString(16).padStart(2,'0') +
             ' len=' + f.data_len;
      if (!f.lrc_ok) { meta += ' <span class="badge badge-err">LRC FAIL</span>'; bad = true; }
      else { meta += ' <span class="badge badge-ok">OK</span>'; }
    } else {
      meta = '<span class="badge badge-err">' + f.error + '</span>';
      bad = true;
    }
    return '<div class="log-row' + (bad ? ' bad' : '') + '">' +
           '<div class="log-time">' + time + '</div>' +
           '<div class="log-meta">' + meta + '</div>' +
           '<div class="log-raw">' + f.raw + '</div>' +
           '</div>';
  }).join('');
}

async function poll() {
  try {
    let resp = await fetch('/data');
    let d = await resp.json();
    render(d);
  } catch (e) {}
}
setInterval(poll, 300);
poll();
</script>
</body>
</html>
"""


def main():
    tcp_thread = threading.Thread(target=tcp_receiver, daemon=True)
    tcp_thread.start()

    httpd = HTTPServer(("", HTTP_PORT), DashboardHandler)
    print(f"Dashboard at http://localhost:{HTTP_PORT}  (relaying {ESP_IP}:{ESP_PORT})")
    webbrowser.open(f"http://localhost:{HTTP_PORT}")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        httpd.shutdown()
        print("Shutting down.")


if __name__ == "__main__":
    main()
