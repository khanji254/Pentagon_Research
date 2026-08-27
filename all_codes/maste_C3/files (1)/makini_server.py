#!/usr/bin/env python3
"""
============================================================================
NEXA ROBOTICS — MAKINI TCP SERVER + DASHBOARD (single-file, combined)
============================================================================
[COMBINED] Server and dashboard merged into one file for a single-file
drop-in deploy — no more keeping makini_server.py and makini_dashboard.html
next to each other on disk. The dashboard HTML/CSS/JS lives in the
DASHBOARD_HTML constant below and is served straight from memory.

If you want to edit the dashboard's look or behavior, edit the HTML inside
DASHBOARD_HTML directly (it's the same file as before, just embedded here
instead of loaded from disk).

ARCHITECTURE (unchanged):
  Mega <--Serial3--> ESP8266 (TCP server :9999) <--TCP--> this script (client)
  this script --HTTP:8080--> browser dashboard

RUN:
  python makini_server.py [ESP_IP]
Then open the URL it prints — load the dashboard FROM this server
(http://<this-machine-ip>:8080/), don't open a file directly (there is no
separate HTML file anymore — it's baked into this script).
============================================================================
"""

import socket
import threading
import json
import time
import sys
from http.server import HTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse

# ---------------------------------------------------------------------------
# CONFIGURATION
# ---------------------------------------------------------------------------
ESP_IP = "192.168.1.172"   # ← your verified-working ESP IP; override via argv[1]
ESP_PORT = 9999
HTTP_PORT = 8080
RECONNECT_DELAY_S = 3

# ---------------------------------------------------------------------------
# GLOBAL STATE (shared between the TCP receiver thread and HTTP handlers)
# ---------------------------------------------------------------------------
# Defaults mirror every field the Mega's telemetry JSON actually sends (see
# mega_controller.ino's Serial3 broadcast block) so the dashboard always has
# something sane to render even before the first real packet arrives.
latest_telemetry = {
    "dir": "UNKNOWN", "mode": "UNKNOWN", "pwr": "UNKNOWN",
    "seq": 0, "uptime_ms": 0,
    "raw": 0, "rpm": 0, "dac": 655, "pct": 0,
    "brake": 0, "latch": 0,
    "attach_adc": 0, "attach_ok": 0,
    "sys_ok": 0, "estop": 0, "key": 0, "opto": 0,
    "rev": 0, "neu": 0, "fwd": 0, "dir_fault": 0,
    "mpu_state": "UNKNOWN", "attach_use": 0,
    "till_verify": 0, "attach_prompt": 0,
    "boot_lock": 0, "boot_lock_remain_ms": 0,
    "latch_ovr": 0, "mode_ovr": 0,
    "connected": False,      # ESP TCP link status — set by this server, not the Mega
    "server_rx_ts": 0,
    "timestamp": 0,
    "rx_packets": 0,
    "rx_debug": 0,
    "rx_parse_errors": 0,
    "last_debug": "",
    "last_line_kind": "none",
}
state_lock = threading.Lock()

tcp_socket = None
tcp_socket_lock = threading.Lock()  # guards sends, since the HTTP thread and receiver thread both touch tcp_socket


# ---------------------------------------------------------------------------
# TCP CLIENT THREAD — connects to the ESP8266's TCP server, reconnects forever
# ---------------------------------------------------------------------------
def tcp_receiver():
    global tcp_socket
    while True:
        s = None
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(10)  # connect timeout
            s.connect((ESP_IP, ESP_PORT))
            s.settimeout(None)  # back to blocking for normal recv()
            with tcp_socket_lock:
                tcp_socket = s
            print(f"[TCP] Connected to {ESP_IP}:{ESP_PORT}")
            with state_lock:
                latest_telemetry["connected"] = True

            buf = ""
            while True:
                data = s.recv(4096)
                if not data:
                    print("[TCP] ESP closed the connection.")
                    break
                buf += data.decode(errors="replace")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    line = line.strip()
                    if not line.startswith("{"):
                        with state_lock:
                            latest_telemetry["last_line_kind"] = "non_json"
                        continue  # debug/noise line from the ESP, not telemetry
                    try:
                        tele = json.loads(line)
                    except json.JSONDecodeError:
                        with state_lock:
                            latest_telemetry["rx_parse_errors"] += 1
                            latest_telemetry["last_line_kind"] = "parse_error"
                        print(f"[TCP] Parse error: {line}")
                        continue
                    with state_lock:
                        latest_telemetry["rx_packets"] += 1
                        latest_telemetry["last_line_kind"] = "debug" if "debug" in tele else "telemetry"
                        if "debug" in tele:
                            latest_telemetry["rx_debug"] += 1
                            latest_telemetry["last_debug"] = str(tele.get("debug", ""))
                            print(f"[ESP DBG] {latest_telemetry['last_debug']}")
                            latest_telemetry["server_rx_ts"] = time.time()
                            latest_telemetry["timestamp"] = time.time()
                            continue

                        latest_telemetry.update(tele)
                        latest_telemetry["connected"] = True
                        latest_telemetry["server_rx_ts"] = time.time()
                        latest_telemetry["timestamp"] = time.time()
                        print(
                            f"[TCP RX] seq={tele.get('seq', '?')} "
                            f"mode={tele.get('mode', '?')} pwr={tele.get('pwr', '?')} "
                            f"rpm={tele.get('rpm', '?')} key={tele.get('key', '?')} "
                            f"sys_ok={tele.get('sys_ok', '?')}"
                        )

        except (socket.timeout, ConnectionRefusedError, OSError) as e:
            print(f"[TCP] Connection error: {e}")
        finally:
            with state_lock:
                latest_telemetry["connected"] = False
            with tcp_socket_lock:
                if tcp_socket is not None:
                    try:
                        tcp_socket.close()
                    except OSError:
                        pass
                    tcp_socket = None
            print(f"[TCP] Disconnected — retrying in {RECONNECT_DELAY_S}s...")
            time.sleep(RECONNECT_DELAY_S)


def send_command(cmd_obj: dict) -> tuple[bool, str]:
    """Send a single JSON command line to the ESP. Returns (ok, message)."""
    line = (json.dumps(cmd_obj) + "\n").encode()
    with tcp_socket_lock:
        if tcp_socket is None:
            return False, "ESP not connected"
        try:
            print(f"[TCP TX] {cmd_obj}")
            tcp_socket.sendall(line)
            return True, "OK"
        except OSError as e:
            return False, f"TCP send failed: {e}"


# ---------------------------------------------------------------------------
# DASHBOARD HTML (embedded — served directly from memory, no file on disk)
# ---------------------------------------------------------------------------
DASHBOARD_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
    <title>MAKINI Control Dashboard | Team Pentagon</title>
    <style>
        :root {
            --bg: #0a0e14;
            --bg2: #141b22;
            --bg3: #1c2430;
            --bd: #2a3440;
            --t1: #e0e4e8;
            --t2: #8899aa;
            --bl: #2196f3;
            --gr: #4caf50;
            --rd: #f44336;
            --yw: #ff9800;
            --cy: #00bcd4;
            --pr: #9c27b0;
            --or: #ff5722;
        }

        * {
            margin: 0;
            padding: 0;
            box-sizing: border-box;
        }

        body {
            font-family: 'Segoe UI', 'Roboto', 'Helvetica Neue', Arial, sans-serif;
            background: var(--bg);
            color: var(--t1);
            min-height: 100vh;
            overflow-x: hidden;
            scroll-behavior: smooth;
        }

        /* ── HEADER ── */
        .header {
            background: linear-gradient(180deg, #1a2332 0%, var(--bg2) 100%);
            border-bottom: 2px solid var(--bl);
            padding: 10px 20px;
            display: flex;
            align-items: center;
            justify-content: space-between;
            position: sticky;
            top: 0;
            z-index: 100;
            flex-wrap: wrap;
            gap: 10px;
        }

        .brand {
            display: flex;
            align-items: center;
            gap: 10px;
        }

        .logo {
            width: 40px;
            height: 40px;
            background: linear-gradient(135deg, var(--bl), var(--pr));
            border-radius: 8px;
            display: flex;
            align-items: center;
            justify-content: center;
            font-weight: 900;
            font-size: 18px;
            color: #fff;
            letter-spacing: 1px;
        }

        .title {
            font-size: 20px;
            font-weight: 700;
            letter-spacing: 1px;
        }

        .title span {
            color: var(--bl);
        }

        .subtitle {
            font-size: 10px;
            color: var(--t2);
            letter-spacing: 2px;
            text-transform: uppercase;
        }

        .conn-status {
            display: flex;
            align-items: center;
            gap: 8px;
            padding: 8px 16px;
            border-radius: 20px;
            font-size: 13px;
            font-weight: 600;
            transition: all 0.3s;
        }

        .conn-ok {
            background: rgba(76, 175, 80, 0.15);
            border: 1px solid rgba(76, 175, 80, 0.4);
            color: var(--gr);
        }

        .conn-err {
            background: rgba(244, 67, 54, 0.15);
            border: 1px solid rgba(244, 67, 54, 0.4);
            color: var(--rd);
        }

        .conn-dot {
            width: 10px;
            height: 10px;
            border-radius: 50%;
            display: inline-block;
        }

        .dot-ok {
            background: var(--gr);
            box-shadow: 0 0 8px var(--gr);
            animation: pulse 2s infinite;
        }

        .dot-err {
            background: var(--rd);
            box-shadow: 0 0 8px var(--rd);
            animation: pulse 1s infinite;
        }

        @keyframes pulse {
            0%,
            100% {
                opacity: 1;
            }
            50% {
                opacity: 0.4;
            }
        }

        /* ── QUICK STATUS BAR ── */
        .quick-bar {
            display: flex;
            gap: 8px;
            padding: 8px 20px;
            background: var(--bg2);
            border-bottom: 1px solid var(--bd);
            flex-wrap: wrap;
            overflow-x: auto;
        }

        .chip {
            padding: 5px 12px;
            border-radius: 14px;
            font-size: 11px;
            font-weight: 600;
            white-space: nowrap;
            letter-spacing: 0.5px;
            transition: all 0.3s;
        }

        .chip-ok {
            background: rgba(76, 175, 80, 0.15);
            color: var(--gr);
            border: 1px solid rgba(76, 175, 80, 0.4);
        }

        .chip-warn {
            background: rgba(255, 152, 0, 0.15);
            color: var(--yw);
            border: 1px solid rgba(255, 152, 0, 0.4);
        }

        .chip-err {
            background: rgba(244, 67, 54, 0.15);
            color: var(--rd);
            border: 1px solid rgba(244, 67, 54, 0.4);
        }

        .chip-info {
            background: rgba(33, 150, 243, 0.15);
            color: var(--bl);
            border: 1px solid rgba(33, 150, 243, 0.4);
        }

        .tab-bar {
            display: flex;
            gap: 10px;
            padding: 10px 20px 0;
            flex-wrap: wrap;
        }

        .tab-pill {
            border: 1px solid var(--bd);
            background: rgba(255, 255, 255, 0.03);
            color: var(--t2);
            border-radius: 999px;
            padding: 8px 14px;
            font-size: 12px;
            font-weight: 700;
            letter-spacing: 0.4px;
            cursor: pointer;
            transition: all 0.2s ease;
        }

        .tab-pill:hover,
        .tab-pill.active {
            color: var(--t1);
            border-color: rgba(33, 150, 243, 0.55);
            background: rgba(33, 150, 243, 0.18);
            box-shadow: 0 0 0 1px rgba(33, 150, 243, 0.15) inset;
        }

        /* ── MAIN GRID ── */
        .grid {
            display: grid;
            grid-template-columns: repeat(auto-fit, minmax(340px, 1fr));
            gap: 14px;
            padding: 16px;
            max-width: 1500px;
            margin: 0 auto;
        }

        /* ── CARDS ── */
        .card {
            background: var(--bg2);
            border: 1px solid var(--bd);
            border-radius: 10px;
            padding: 16px;
            transition: border-color 0.3s;
        }

        .card:hover {
            border-color: rgba(33, 150, 243, 0.3);
        }

        .card-head {
            display: flex;
            align-items: center;
            gap: 10px;
            margin-bottom: 14px;
            padding-bottom: 10px;
            border-bottom: 1px solid var(--bd);
        }

        .card-icon {
            width: 34px;
            height: 34px;
            border-radius: 7px;
            display: flex;
            align-items: center;
            justify-content: center;
            font-size: 18px;
        }

        .ic-blue {
            background: rgba(33, 150, 243, 0.2);
            color: var(--bl);
        }

        .ic-green {
            background: rgba(76, 175, 80, 0.2);
            color: var(--gr);
        }

        .ic-red {
            background: rgba(244, 67, 54, 0.2);
            color: var(--rd);
        }

        .ic-yellow {
            background: rgba(255, 152, 0, 0.2);
            color: var(--yw);
        }

        .ic-cyan {
            background: rgba(0, 188, 212, 0.2);
            color: var(--cy);
        }

        .card-title {
            font-size: 12px;
            font-weight: 600;
            text-transform: uppercase;
            letter-spacing: 1px;
            color: var(--t2);
        }

        /* ── METRICS ── */
        .row {
            display: flex;
            justify-content: space-between;
            align-items: center;
            padding: 6px 0;
            border-bottom: 1px solid rgba(255, 255, 255, 0.03);
        }

        .label {
            font-size: 12px;
            color: var(--t2);
        }

        .value {
            font-size: 13px;
            font-weight: 600;
            font-family: 'Consolas', 'Monaco', 'Courier New', monospace;
        }

        .v-g {
            color: var(--gr);
        }

        .v-r {
            color: var(--rd);
        }

        .v-y {
            color: var(--yw);
        }

        .v-b {
            color: var(--bl);
        }

        .v-c {
            color: var(--cy);
        }

        .v-w {
            color: var(--t1);
        }

        /* ── BADGE ── */
        .badge {
            display: inline-block;
            padding: 4px 10px;
            border-radius: 12px;
            font-size: 11px;
            font-weight: 600;
            letter-spacing: 0.5px;
            transition: all 0.3s;
        }

        .b-ok {
            background: rgba(76, 175, 80, 0.15);
            color: var(--gr);
            border: 1px solid rgba(76, 175, 80, 0.4);
        }

        .b-w {
            background: rgba(255, 152, 0, 0.15);
            color: var(--yw);
            border: 1px solid rgba(255, 152, 0, 0.4);
        }

        .b-e {
            background: rgba(244, 67, 54, 0.15);
            color: var(--rd);
            border: 1px solid rgba(244, 67, 54, 0.4);
        }

        .b-i {
            background: rgba(33, 150, 243, 0.15);
            color: var(--bl);
            border: 1px solid rgba(33, 150, 243, 0.4);
        }

        /* ── GAUGE ── */
        .gauge-wrap {
            display: flex;
            align-items: center;
            justify-content: center;
            gap: 16px;
            padding: 8px 0;
        }

        .gauge-ring {
            width: 130px;
            height: 130px;
            position: relative;
            flex-shrink: 0;
        }

        .gauge-svg {
            transform: rotate(-90deg);
        }

        .gauge-bg {
            fill: none;
            stroke: var(--bg3);
            stroke-width: 10;
        }

        .gauge-fill {
            fill: none;
            stroke-width: 10;
            stroke-linecap: round;
            transition: stroke-dashoffset 0.4s ease, stroke 0.4s ease;
        }

        .gauge-center {
            position: absolute;
            top: 50%;
            left: 50%;
            transform: translate(-50%, -50%);
            text-align: center;
        }

        .gauge-val {
            font-size: 28px;
            font-weight: 700;
            font-family: 'Consolas', 'Monaco', monospace;
            transition: color 0.3s;
        }

        .gauge-unit {
            font-size: 10px;
            color: var(--t2);
            text-transform: uppercase;
        }

        /* ── SLIDER ── */
        .slider-group {
            display: flex;
            align-items: center;
            gap: 14px;
            margin: 8px 0;
        }

        .slider-vert-wrap {
            position: relative;
            height: 200px;
            width: 50px;
        }

        .slider-vert {
            -webkit-appearance: none;
            appearance: none;
            width: 200px;
            height: 8px;
            background: var(--bg3);
            border-radius: 4px;
            outline: none;
            transform: rotate(-90deg);
            transform-origin: 100px 100px;
            cursor: pointer;
        }

        .slider-vert::-webkit-slider-thumb {
            -webkit-appearance: none;
            width: 30px;
            height: 30px;
            border-radius: 50%;
            background: var(--bl);
            border: 3px solid #fff;
            cursor: pointer;
            box-shadow: 0 0 12px rgba(33, 150, 243, 0.5);
            transition: all 0.2s;
        }

        .slider-vert::-webkit-slider-thumb:active {
            background: #1976d2;
            box-shadow: 0 0 20px rgba(33, 150, 243, 0.8);
        }

        .slider-val-display {
            text-align: center;
            min-width: 70px;
        }

        .slider-pct {
            font-size: 34px;
            font-weight: 700;
            font-family: 'Consolas', 'Monaco', monospace;
            transition: color 0.3s;
        }

        .slider-dac {
            font-size: 11px;
            color: var(--t2);
            margin-top: 4px;
        }

        .slider-label-sm {
            font-size: 10px;
            color: var(--t2);
            margin-top: 2px;
        }

        /* ── DIRECTION ── */
        .dir-group {
            display: flex;
            gap: 6px;
            margin: 8px 0;
        }

        .dir-box {
            flex: 1;
            padding: 10px 6px;
            text-align: center;
            border-radius: 7px;
            border: 2px solid var(--bd);
            font-weight: 700;
            font-size: 11px;
            text-transform: uppercase;
            letter-spacing: 1px;
            opacity: 0.35;
            transition: all 0.3s;
        }

        .dir-active-fwd {
            opacity: 1;
            border-color: var(--gr);
            background: rgba(76, 175, 80, 0.15);
            color: var(--gr);
        }

        .dir-active-rev {
            opacity: 1;
            border-color: var(--or);
            background: rgba(255, 87, 34, 0.15);
            color: var(--or);
        }

        .dir-active-neu {
            opacity: 1;
            border-color: var(--yw);
            background: rgba(255, 152, 0, 0.15);
            color: var(--yw);
        }

        /* ── BUTTONS ── */
        .btn {
            padding: 12px 18px;
            border: 2px solid var(--bd);
            border-radius: 8px;
            background: var(--bg3);
            color: var(--t1);
            font-size: 13px;
            font-weight: 600;
            cursor: pointer;
            transition: all 0.2s;
            text-transform: uppercase;
            letter-spacing: 1px;
            width: 100%;
            margin: 4px 0;
        }

        .btn:hover {
            border-color: var(--bl);
            background: rgba(33, 150, 243, 0.1);
        }

        .btn:active {
            transform: scale(0.97);
        }

        .btn-estop {
            border-color: var(--rd);
            color: var(--rd);
            background: rgba(244, 67, 54, 0.15);
            font-size: 16px;
            padding: 16px;
            letter-spacing: 2px;
            font-weight: 700;
        }

        .btn-estop:hover {
            background: rgba(244, 67, 54, 0.3);
            border-color: #f44336;
        }

        .btn-estop.active {
            background: var(--rd);
            color: #fff;
            animation: estop-flash 0.8s infinite;
        }

        @keyframes estop-flash {
            0%,
            100% {
                box-shadow: 0 0 0 0 rgba(244, 67, 54, 0.6);
            }
            50% {
                box-shadow: 0 0 30px 15px rgba(244, 67, 54, 0);
            }
        }

        .btn-clear {
            border-color: var(--gr);
            color: var(--gr);
            background: rgba(76, 175, 80, 0.15);
        }

        .btn-clear:hover {
            background: rgba(76, 175, 80, 0.3);
        }

        /* ── PRESETS ── */
        .preset-grid {
            display: grid;
            grid-template-columns: 1fr 1fr;
            gap: 6px;
            margin-top: 8px;
        }

        .preset-btn {
            padding: 10px;
            border: 2px solid var(--bd);
            border-radius: 7px;
            background: var(--bg3);
            color: var(--t1);
            cursor: pointer;
            font-weight: 600;
            text-align: center;
            transition: all 0.2s;
            font-size: 12px;
        }

        .preset-btn:hover {
            border-color: var(--cy);
            background: rgba(0, 188, 212, 0.15);
        }

        .preset-btn.selected {
            border-color: var(--cy);
            background: rgba(0, 188, 212, 0.25);
            box-shadow: 0 0 12px rgba(0, 188, 212, 0.2);
        }

        .preset-label {
            font-size: 10px;
            color: var(--t2);
            display: block;
        }

        .preset-value {
            font-size: 15px;
            font-weight: 700;
        }

        /* ── MODE SELECTOR ── */
        .mode-group {
            display: flex;
            gap: 6px;
            margin-top: 10px;
        }

        .mode-btn {
            flex: 1;
            padding: 12px;
            border: 2px solid var(--bd);
            border-radius: 8px;
            background: var(--bg3);
            color: var(--t2);
            cursor: pointer;
            font-weight: 600;
            text-align: center;
            transition: all 0.2s;
            font-size: 13px;
            text-transform: uppercase;
            letter-spacing: 1px;
        }

        .mode-btn:hover {
            border-color: var(--bl);
            color: var(--t1);
        }

        .mode-btn.active-attach {
            border-color: var(--bl);
            background: rgba(33, 150, 243, 0.2);
            color: var(--bl);
            box-shadow: 0 0 12px rgba(33, 150, 243, 0.2);
        }

        .mode-btn.active-tiller {
            border-color: var(--pr);
            background: rgba(156, 39, 176, 0.2);
            color: var(--pr);
            box-shadow: 0 0 12px rgba(156, 39, 176, 0.2);
        }

        /* ── TOGGLE ── */
        .toggle-row {
            display: flex;
            justify-content: space-between;
            align-items: center;
            padding: 8px 0;
            border-top: 1px solid var(--bd);
            margin-top: 6px;
        }

        .toggle-label {
            font-size: 13px;
            font-weight: 600;
        }

        .toggle-desc {
            font-size: 10px;
            color: var(--t2);
        }

        .toggle-switch {
            position: relative;
            width: 48px;
            height: 26px;
            flex-shrink: 0;
        }

        .toggle-switch input {
            opacity: 0;
            width: 0;
            height: 0;
        }

        .toggle-slider {
            position: absolute;
            cursor: pointer;
            top: 0;
            left: 0;
            right: 0;
            bottom: 0;
            background: var(--bg3);
            border: 2px solid var(--bd);
            border-radius: 26px;
            transition: all 0.3s;
        }

        .toggle-slider:before {
            position: absolute;
            content: "";
            height: 18px;
            width: 18px;
            left: 2px;
            bottom: 2px;
            background: var(--t2);
            border-radius: 50%;
            transition: all 0.3s;
        }

        input:checked+.toggle-slider {
            background: rgba(76, 175, 80, 0.3);
            border-color: var(--gr);
        }

        input:checked+.toggle-slider:before {
            transform: translateX(22px);
            background: var(--gr);
            box-shadow: 0 0 8px rgba(76, 175, 80, 0.5);
        }

        /* ── PROGRESS BAR ── */
        .prog-bar {
            height: 5px;
            background: var(--bg3);
            border-radius: 3px;
            overflow: hidden;
            margin: 6px 0;
        }

        .prog-fill {
            height: 100%;
            background: linear-gradient(90deg, var(--yw), var(--gr));
            border-radius: 3px;
            transition: width 0.3s;
        }

        /* ── FOOTER ── */
        .footer {
            text-align: center;
            padding: 14px;
            color: var(--t2);
            font-size: 10px;
            letter-spacing: 1px;
            border-top: 1px solid var(--bd);
            margin-top: 16px;
        }

        .footer span {
            color: var(--bl);
        }

        /* ── RESPONSIVE ── */
        @media (max-width: 768px) {
            .grid {
                grid-template-columns: 1fr;
                padding: 8px;
                gap: 8px;
            }
            .header {
                padding: 8px 12px;
            }
            .title {
                font-size: 16px;
            }
            .slider-vert-wrap {
                height: 160px;
            }
            .slider-vert {
                width: 160px;
                transform-origin: 80px 80px;
            }
            .gauge-ring {
                width: 100px;
                height: 100px;
            }
            .gauge-val {
                font-size: 22px;
            }
        }
    </style>
</head>
<body>
<div class="header">
    <div class="brand">
        <div class="logo">NX</div>
        <div>
            <div class="title">MAKINI <span>Control</span></div>
            <div class="subtitle">Team Pentagon &middot; Nexa Robotics</div>
        </div>
    </div>
    <div id="connStatus" class="conn-status conn-err">
        <span id="connDot" class="conn-dot dot-err"></span>
        <span id="connText">Disconnected</span>
    </div>
</div>

<div class="quick-bar" id="quickBar">
    <span id="chipEstop" class="chip chip-ok">E-STOP: CLEAR</span>
    <span id="chipBoot" class="chip chip-info" style="display:none;">BOOT LOCK</span>
    <span id="chipPermit" class="chip chip-err">DRIVE: NOT PERMITTED</span>
    <span id="chipBrake" class="chip chip-ok">BRAKE: RELEASED</span>
    <span id="chipAttach" class="chip chip-warn">ATTACH: NOT FOUND</span>
    <span id="chipDirFault" class="chip chip-err" style="display:none;">SELECTOR FAULT</span>
</div>

<div class="tab-bar" id="tabBar">
    <button class="tab-pill active" data-target="sec-live" onclick="jumpToSection('sec-live', this)">⚡ Live</button>
    <button class="tab-pill" data-target="sec-safety" onclick="jumpToSection('sec-safety', this)">🛡 Safety</button>
    <button class="tab-pill" data-target="sec-motion" onclick="jumpToSection('sec-motion', this)">📡 Motion</button>
    <button class="tab-pill" data-target="sec-link" onclick="jumpToSection('sec-link', this)">🧭 Link</button>
    <button class="tab-pill" data-target="sec-raw" onclick="jumpToSection('sec-raw', this)">🧾 Raw</button>
</div>

<div class="grid">

    <!-- ── DRIVE & DIRECTION ── -->
    <div class="card" id="sec-live">
        <div class="card-head">
            <div class="card-icon ic-blue">&#8663;</div>
            <div class="card-title">Drive &amp; Direction</div>
        </div>
        <div class="dir-group">
            <div id="dirRev" class="dir-box">Reverse</div>
            <div id="dirNeu" class="dir-box">Neutral</div>
            <div id="dirFwd" class="dir-box">Forward</div>
        </div>
        <div class="row"><span class="label">Mode</span><span id="modeVal" class="value v-b">ATTACH</span></div>
        <div class="row"><span class="label">Power Status</span><span id="pwrVal" class="value v-w">UNKNOWN</span></div>
        <div class="row"><span class="label">Direction Fault</span><span id="dirFaultVal" class="badge b-ok">NO</span></div>
    </div>

    <!-- ── THROTTLE ── -->
    <div class="card">
        <div class="card-head">
            <div class="card-icon ic-green">&#9889;</div>
            <div class="card-title">Throttle</div>
        </div>
        <div class="gauge-wrap">
            <div class="gauge-ring">
                <svg class="gauge-svg" width="130" height="130" viewBox="0 0 130 130">
                    <circle class="gauge-bg" cx="65" cy="65" r="56"/>
                    <circle id="gaugeFill" class="gauge-fill" cx="65" cy="65" r="56"
                            stroke="#4caf50" stroke-dasharray="351.86" stroke-dashoffset="351.86"/>
                </svg>
                <div class="gauge-center">
                    <div id="throttlePct" class="gauge-val" style="color:#4caf50">0</div>
                    <div class="gauge-unit">% Throttle</div>
                </div>
            </div>
        </div>
        <div class="row"><span class="label">Raw ADC</span><span id="rawVal" class="value">0</span></div>
        <div class="row"><span class="label">RPM</span><span id="rpmVal" class="value v-c">0</span></div>
        <div class="row"><span class="label">DAC Steps</span><span id="dacVal" class="value v-b">655</span></div>
    </div>

    <!-- ── ATTACHMENT ── -->
    <div class="card">
        <div class="card-head">
            <div class="card-icon ic-cyan">&#9881;</div>
            <div class="card-title">Attachment</div>
        </div>
        <div class="row"><span class="label">ADC Raw</span><span id="attachAdcVal" class="value">0</span></div>
        <div class="row"><span class="label">Valid Window</span><span class="value v-w">700 – 900</span></div>
        <div class="row"><span class="label">Detected</span><span id="attachOkVal" class="badge b-e">NOT FOUND</span></div>
        <div class="row"><span class="label">In Use (MPU)</span><span id="attachUseVal" class="badge b-i">NO</span></div>
    </div>

    <!-- ── SAFETY & INTERLOCKS ── -->
    <div class="card" id="sec-safety">
        <div class="card-head">
            <div class="card-icon ic-red">&#9888;</div>
            <div class="card-title">Safety &amp; Interlocks</div>
        </div>
        <div class="row"><span class="label">Brake</span><span id="brakeVal" class="badge b-ok">RELEASED</span></div>
        <div class="row"><span class="label">E-Stop</span><span id="estopVal" class="badge b-ok">CLEAR</span></div>
        <div class="row"><span class="label">Cruise Latch</span><span id="latchVal" class="badge b-ok">OFF</span></div>
        <div class="row"><span class="label">Drive Permit</span><span id="sysOkVal" class="badge b-e">NO</span></div>
        <div class="row"><span class="label">Key Switch Out</span><span id="keyVal" class="value">LOW</span></div>
        <div class="row"><span class="label">Opto Kill</span><span id="optoVal" class="value">OFF</span></div>
        <div id="bootLockRow" class="row" style="display:none;">
            <span class="label">Boot Lockout</span><span id="bootLockVal" class="badge b-w">ACTIVE</span>
        </div>
        <div class="prog-bar" id="bootLockBarWrap" style="display:none;">
            <div id="bootLockBar" class="prog-fill" style="width:100%"></div>
        </div>
    </div>

    <!-- ── MPU MOTION ── -->
    <div class="card" id="sec-motion">
        <div class="card-head">
            <div class="card-icon ic-yellow">&#128225;</div>
            <div class="card-title">Motion (MPU6050)</div>
        </div>
        <div class="row"><span class="label">State</span><span id="mpuStateVal" class="value v-w">UNKNOWN</span></div>
        <div class="row"><span class="label">Tiller Verify</span><span id="tillVerifyVal" class="badge b-i">IDLE</span></div>
        <div class="row"><span class="label">Attach Prompt</span><span id="attachPromptVal" class="badge b-ok">CLEAR</span></div>
    </div>

    <!-- ── REMOTE CONTROLS ── -->
    <div class="card">
        <div class="card-head">
            <div class="card-icon ic-red">&#9673;</div>
            <div class="card-title">Recovery Controls</div>
        </div>
        <button class="btn btn-estop" id="btnEstop" onclick="sendCmd({cmd:'estop'})">⚠ E-STOP</button>
        <button class="btn btn-clear" id="btnClear" onclick="sendCmd({cmd:'clear'})">✓ Clear / Resume</button>
        <div style="margin-top:10px; color:var(--t2); font-size:12px; line-height:1.5;">
            Only recovery actions remain here. All throttle, mode, and latch controls are intentionally removed from the dashboard.
        </div>
    </div>

    <!-- ── CONNECTION / RAW TELEMETRY ── -->
    <div class="card" id="sec-link">
        <div class="card-head">
            <div class="card-icon ic-blue">&#128225;</div>
            <div class="card-title">Connection</div>
        </div>
        <div class="row"><span class="label">Server</span><span id="serverUrl" class="value v-b">—</span></div>
        <div class="row"><span class="label">Last Update</span><span id="lastUpdateVal" class="value">—</span></div>
        <details id="sec-raw" style="margin-top:10px;">
            <summary style="cursor:pointer; color:var(--t2); font-size:12px;">Raw telemetry JSON</summary>
            <pre id="rawJson" style="font-size:11px; color:var(--t2); max-height:220px; overflow:auto; margin-top:8px;"></pre>
        </details>
    </div>

    <!-- ── TRANSPORT DIAGNOSTICS ── -->
    <div class="card" id="sec-transport">
        <div class="card-head">
            <div class="card-icon ic-cyan">&#128640;</div>
            <div class="card-title">Transport Diagnostics</div>
        </div>
        <div class="row"><span class="label">RX Packets</span><span id="rxPacketsVal" class="value v-c">0</span></div>
        <div class="row"><span class="label">RX Debug</span><span id="rxDebugVal" class="value v-c">0</span></div>
        <div class="row"><span class="label">Parse Errors</span><span id="rxParseErrVal" class="value v-r">0</span></div>
        <div class="row"><span class="label">Last Kind</span><span id="lastKindVal" class="badge b-i">none</span></div>
        <div class="row"><span class="label">Last Debug</span><span id="lastDebugVal" class="value v-w">—</span></div>
        <div class="row"><span class="label">Seq / Uptime</span><span id="seqVal" class="value v-b">0 / 0</span></div>
    </div>

</div>

<div class="footer">NEXA ROBOTICS &middot; <span>TEAM PENTAGON</span> &middot; MAKINI CONTROL SYSTEM</div>

<script>
    // ─── CONFIGURATION ───────────────────────────
    // This page is meant to be loaded FROM the server (http://<ip>:8080/),
    // in which case relative paths just work (same origin). The file://
    // fallback below is only a safety net in case someone opens the file
    // directly off disk anyway.
    const API_BASE = (window.location.protocol === 'file:' || !window.location.hostname)
        ? 'http://localhost:8080'
        : '';
    const DAC_MIN = 655;
    const DAC_MAX = 3440;
    const GAUGE_CIRC = 2 * Math.PI * 56; // ~351.86
    const STALE_MS = 1500; // no telemetry update in this long -> treat as stale even if socket says "connected"

    let selectedMode = null; // 'ATTACH' | 'TILLER' | null (unknown yet)

    document.getElementById('serverUrl').textContent = window.location.host || API_BASE || 'localhost:8080';

    function setBadge(el, ok, textOk, textBad) {
        el.textContent = ok ? textOk : textBad;
        el.className = 'badge ' + (ok ? 'b-ok' : 'b-e');
    }

    function updateDashboard(data) {
        const now = Date.now() / 1000;
        const receivedAt = data.server_rx_ts || data.timestamp || 0;
        const fresh = (now - receivedAt) < STALE_MS / 1000;

        // ── Connection banner ──
        const connStatus = document.getElementById('connStatus');
        const connDot = document.getElementById('connDot');
        const connText = document.getElementById('connText');
        connStatus.className = 'conn-status ' + (fresh ? 'conn-ok' : 'conn-err');
        connDot.className = 'conn-dot ' + (fresh ? 'dot-ok' : 'dot-err');
        connText.textContent = fresh ? 'Connected' : (data.connected ? 'Stale telemetry' : 'Disconnected');

        document.getElementById('lastUpdateVal').textContent =
            receivedAt ? new Date(receivedAt * 1000).toLocaleTimeString() : '—';

        // ── Quick status chips ──
        const estop = !!data.estop;
        const chipEstop = document.getElementById('chipEstop');
        chipEstop.textContent = 'E-STOP: ' + (estop ? 'ACTIVE' : 'CLEAR');
        chipEstop.className = 'chip ' + (estop ? 'chip-err' : 'chip-ok');

        const chipBoot = document.getElementById('chipBoot');
        if (data.boot_lock) {
            const secs = Math.ceil((data.boot_lock_remain_ms || 0) / 1000);
            chipBoot.style.display = '';
            chipBoot.textContent = `BOOT LOCK: ${secs}s`;
        } else {
            chipBoot.style.display = 'none';
        }

        const permitted = !!data.sys_ok;
        const chipPermit = document.getElementById('chipPermit');
        chipPermit.textContent = 'DRIVE: ' + (permitted ? 'PERMITTED' : 'NOT PERMITTED');
        chipPermit.className = 'chip ' + (permitted ? 'chip-ok' : 'chip-err');

        const braked = !!data.brake;
        const chipBrake = document.getElementById('chipBrake');
        chipBrake.textContent = 'BRAKE: ' + (braked ? 'ENGAGED' : 'RELEASED');
        chipBrake.className = 'chip ' + (braked ? 'chip-warn' : 'chip-ok');

        const attached = !!data.attach_ok;
        const chipAttach = document.getElementById('chipAttach');
        chipAttach.textContent = 'ATTACH: ' + (attached ? 'DETECTED' : 'NOT FOUND');
        chipAttach.className = 'chip ' + (attached ? 'chip-ok' : 'chip-warn');

        const chipDirFault = document.getElementById('chipDirFault');
        chipDirFault.style.display = data.dir_fault ? '' : 'none';

        // ── Direction & mode ──
        document.getElementById('dirRev').className = 'dir-box' + (data.rev ? ' dir-active-rev' : '');
        document.getElementById('dirNeu').className = 'dir-box' + (data.neu ? ' dir-active-neu' : '');
        document.getElementById('dirFwd').className = 'dir-box' + (data.fwd ? ' dir-active-fwd' : '');

        document.getElementById('modeVal').textContent = data.mode || 'UNKNOWN';
        document.getElementById('pwrVal').textContent = data.pwr || 'UNKNOWN';
        setBadge(document.getElementById('dirFaultVal'), !data.dir_fault, 'NO', 'FAULT!');

        // ── Throttle gauge ──
        const pct = data.pct || 0;
        document.getElementById('throttlePct').textContent = pct;
        const offset = GAUGE_CIRC - (pct / 100) * GAUGE_CIRC;
        const gaugeFill = document.getElementById('gaugeFill');
        gaugeFill.setAttribute('stroke-dashoffset', offset);
        const col = pct > 75 ? '#f44336' : pct > 50 ? '#ff9800' : '#4caf50';
        gaugeFill.setAttribute('stroke', col);
        document.getElementById('throttlePct').style.color = col;
        document.getElementById('rawVal').textContent = data.raw ?? 0;
        document.getElementById('rpmVal').textContent = data.rpm ?? 0;
        document.getElementById('dacVal').textContent = data.dac ?? DAC_MIN;

        // ── Attachment ──
        document.getElementById('attachAdcVal').textContent = data.attach_adc ?? 0;
        setBadge(document.getElementById('attachOkVal'), attached, 'DETECTED', 'NOT FOUND');
        const inUse = !!data.attach_use;
        const attachUseEl = document.getElementById('attachUseVal');
        attachUseEl.textContent = inUse ? 'YES' : 'NO';
        attachUseEl.className = 'badge ' + (inUse ? 'b-i' : 'b-ok');

        // ── Safety & interlocks ──
        setBadge(document.getElementById('brakeVal'), !braked, 'RELEASED', 'ENGAGED');
        setBadge(document.getElementById('estopVal'), !estop, 'CLEAR', 'ACTIVE');
        const latched = !!data.latch;
        setBadge(document.getElementById('latchVal'), !latched, 'OFF', 'ON');
        setBadge(document.getElementById('sysOkVal'), permitted, 'YES', 'NO');
        document.getElementById('keyVal').textContent = data.key ? 'HIGH' : 'LOW';
        document.getElementById('optoVal').textContent = data.opto ? 'KILL' : 'OK';

        const bootLockRow = document.getElementById('bootLockRow');
        const bootLockBarWrap = document.getElementById('bootLockBarWrap');
        if (data.boot_lock) {
            bootLockRow.style.display = '';
            bootLockBarWrap.style.display = '';
            const remainPct = Math.max(0, Math.min(100, ((data.boot_lock_remain_ms || 0) / 120000) * 100));
            document.getElementById('bootLockBar').style.width = remainPct + '%';
        } else {
            bootLockRow.style.display = 'none';
            bootLockBarWrap.style.display = 'none';
        }

        // ── MPU motion ──
        document.getElementById('mpuStateVal').textContent = data.mpu_state || 'UNKNOWN';
        const verifying = !!data.till_verify;
        const tillEl = document.getElementById('tillVerifyVal');
        tillEl.textContent = verifying ? 'VERIFYING…' : 'IDLE';
        tillEl.className = 'badge ' + (verifying ? 'b-w' : 'b-i');
        setBadge(document.getElementById('attachPromptVal'), !data.attach_prompt, 'CLEAR', 'ATTACH TOOL!');

        // ── Recovery controls ──
        document.getElementById('btnEstop').classList.toggle('active', estop);
        document.getElementById('btnClear').textContent = estop ? '✓ Clear E-Stop' : '✓ Clear / Resume';

        // ── Transport diagnostics ──
        document.getElementById('rxPacketsVal').textContent = data.rx_packets ?? 0;
        document.getElementById('rxDebugVal').textContent = data.rx_debug ?? 0;
        document.getElementById('rxParseErrVal').textContent = data.rx_parse_errors ?? 0;
        const lastKind = document.getElementById('lastKindVal');
        const kind = data.last_line_kind || 'none';
        lastKind.textContent = kind;
        lastKind.className = 'badge ' + (kind === 'telemetry' ? 'b-ok' : kind === 'debug' ? 'b-i' : kind === 'parse_error' ? 'b-e' : 'b-w');
        document.getElementById('lastDebugVal').textContent = data.last_debug || '—';
        document.getElementById('seqVal').textContent = (data.seq ?? 0) + ' / ' + (data.uptime_ms ?? 0) + 'ms';

        // ── Raw JSON ──
        document.getElementById('rawJson').textContent = JSON.stringify(data, null, 2);
    }

    async function sendCmd(obj) {
        try {
            const resp = await fetch(`${API_BASE}/api/command`, {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify(obj)
            });
            if (!resp.ok) console.error('Command failed:', await resp.text());
        } catch (e) {
            console.error('Command error:', e);
        }
    }

    function jumpToSection(id, button) {
        document.querySelectorAll('.tab-pill').forEach((el) => el.classList.remove('active'));
        button.classList.add('active');
        const target = document.getElementById(id);
        if (target) target.scrollIntoView({ behavior: 'smooth', block: 'start' });
    }

    // ─── POLL LOOP ───────────────────────────
    async function poll() {
        try {
            const resp = await fetch(`${API_BASE}/api/telemetry`);
            const data = await resp.json();
            updateDashboard(data);
        } catch (e) {
            const connStatus = document.getElementById('connStatus');
            connStatus.className = 'conn-status conn-err';
            document.getElementById('connDot').className = 'conn-dot dot-err';
            document.getElementById('connText').textContent = 'Server unreachable';
        }
    }
    poll();
    setInterval(poll, 200);
</script>
</body>
</html>
"""


# ---------------------------------------------------------------------------
# HTTP REQUEST HANDLER
# ---------------------------------------------------------------------------
class MakiniHandler(BaseHTTPRequestHandler):
    def _cors(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def do_OPTIONS(self):
        self.send_response(204)
        self._cors()
        self.end_headers()

    def do_GET(self):
        path = urlparse(self.path).path

        # ── / or /makini_dashboard.html ── serve the embedded dashboard ──
        if path in ("/", "/makini_dashboard.html"):
            body = DASHBOARD_HTML.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self._cors()
            self.end_headers()
            self.wfile.write(body)
            return

        # ── /api/telemetry — current snapshot ──
        if path == "/api/telemetry":
            with state_lock:
                body = json.dumps(latest_telemetry).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self._cors()
            self.end_headers()
            self.wfile.write(body)
            return

        # ── /api/status — connection/config info ──
        if path == "/api/status":
            with state_lock:
                connected = latest_telemetry["connected"]
            status = {
                "esp_connected": connected,
                "esp_ip": ESP_IP,
                "esp_port": ESP_PORT,
                "http_port": HTTP_PORT,
            }
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self._cors()
            self.end_headers()
            self.wfile.write(json.dumps(status).encode())
            return

        self.send_response(404)
        self._cors()
        self.end_headers()

    def do_POST(self):
        if self.path != "/api/command":
            self.send_response(404)
            self._cors()
            self.end_headers()
            return

        try:
            length = int(self.headers.get("Content-Length", 0))
            raw = self.rfile.read(length).decode()
            cmd_obj = json.loads(raw)
        except (ValueError, json.JSONDecodeError) as e:
            self.send_response(400)
            self._cors()
            self.end_headers()
            self.wfile.write(json.dumps({"ok": False, "error": f"bad request: {e}"}).encode())
            return

        ok, msg = send_command(cmd_obj)
        print(f"[CMD] {'sent' if ok else 'FAILED'}: {cmd_obj} ({msg})")
        self.send_response(200 if ok else 503)
        self.send_header("Content-Type", "application/json")
        self._cors()
        self.end_headers()
        self.wfile.write(json.dumps({"ok": ok, "message": msg}).encode())

    def log_message(self, format, *args):
        pass  # suppress the default request log spam


def get_local_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "127.0.0.1"


def main():
    global ESP_IP
    if len(sys.argv) > 1:
        ESP_IP = sys.argv[1]
    print(f"[CONFIG] ESP TCP target: {ESP_IP}:{ESP_PORT}")

    threading.Thread(target=tcp_receiver, daemon=True).start()

    local_ip = get_local_ip()
    httpd = HTTPServer(("0.0.0.0", HTTP_PORT), MakiniHandler)
    print(f"🌐 Dashboard: http://{local_ip}:{HTTP_PORT}/")
    print("   (single-file server — dashboard is embedded, nothing else to copy)")
    print()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down.")
        httpd.shutdown()


if __name__ == "__main__":
    main()
