import socket,json
with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
    s.bind(('',5008))
    while True:
        data,addr=s.recvfrom(4096)
        try: print(addr,json.loads(data))
        except ValueError: pass
