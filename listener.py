import socket

HOST = "0.0.0.0"
PORT = 5001

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((HOST, PORT))

print(f"listening on {HOST}:{PORT}")

while True:
    data, addr = sock.recvfrom(65535)
    print("packet from", addr)
    print(data.decode())