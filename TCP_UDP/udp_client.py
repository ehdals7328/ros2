import socket

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# connect() 없이 목적지 IP/포트를 적어 바로 발사 (서버 꺼져 있어도 에러 없음)
s.sendto(b"HELLO UDP", ('127.0.0.1', 5002))

s.close()