#!/usr/bin/env python3
"""
Minimal test client for the RS485 -> ESP8266 -> TCP raw relay.
Connects to the ESP's TCP server and prints every raw line it receives,
with a timestamp, so you can confirm the RS485 stream is arriving intact.

Usage:
    python3 tcp_relay_test.py [ESP_IP] [PORT]
"""

import socket
import sys
import time

ESP_IP = sys.argv[1] if len(sys.argv) > 1 else "192.168.1.103"
ESP_PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 9999

def main():
    while True:
        try:
            print(f"[+] Connecting to {ESP_IP}:{ESP_PORT} ...")
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                sock.connect((ESP_IP, ESP_PORT))
                print("[+] Connected. Waiting for data...\n")
                buf = b""
                while True:
                    data = sock.recv(4096)
                    if not data:
                        print("[-] Server closed the connection.")
                        break
                    buf += data
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        ts = time.strftime("%H:%M:%S")
                        print(f"[{ts}] {line.decode(errors='replace').strip()}")
        except (ConnectionRefusedError, OSError) as e:
            print(f"[!] Connection error: {e}")
        print("[i] Retrying in 3 seconds...\n")
        time.sleep(3)

if __name__ == "__main__":
    main()
