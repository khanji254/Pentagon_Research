# udp_receiver.py
import socket

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", 9999))
print("Listening on UDP 9999... (Ctrl+C to stop)")
try:
    while True:
        data, addr = sock.recvfrom(1024)
        print(f"From {addr}: {data.decode()}")
except KeyboardInterrupt:
    sock.close()