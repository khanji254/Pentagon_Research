# udp_sender.py
import socket
import sys

if len(sys.argv) < 2:
    print("Usage: python udp_sender.py <message>")
    sys.exit(1)

msg = " ".join(sys.argv[1:])
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
# Send to broadcast or specific ESP IP. Since we don't know ESP IP, use the receiver to get it, or set target IP manually.
target = ("192.168.1.174", 9999)  # change to ESP's IP from serial monitor
sock.sendto(msg.encode(), target)
print(f"Sent '{msg}' to {target}")