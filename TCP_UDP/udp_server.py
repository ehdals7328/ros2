import socket

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(('127.0.0.1', 5002))

data, addr = s.recvfrom(1024)  # 연결 없이 들어오는 패킷 즉시 수신
print("수신:", data.decode(), "from", addr)

s.close()