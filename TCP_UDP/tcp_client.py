import socket

s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
s.connect(('127.0.0.1', 5001))  # 서버 연결 (서버 없으면 에러)

s.sendall(b"HELLO TCP")         # 데이터 전송 (OS가 유실 시 자동 재전송)
print("응답:", s.recv(1024).decode())

s.close()