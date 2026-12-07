import socket

s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
s.bind(('127.0.0.1', 5001))
s.listen(1)

conn, addr = s.accept()  # 연결 수락 (Handshake)
data = conn.recv(1024)   # OS가 순서 맞춰 조립해 준 데이터 읽기
print("수신:", data.decode())
conn.sendall(b"OK")      # 응답 전송

conn.close()
s.close()