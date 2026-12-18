# 步驟 17-②：收 ZIG SIM 的 UDP，印出四元數和每秒筆數
import json, socket, time

PORT = 50000

def find_quat(d):
    """在 JSON 裡找名字含 quaternion 的欄位"""
    if isinstance(d, dict):
        for k, v in d.items():
            if "quaternion" in k.lower():
                return v
            r = find_quat(v)
            if r is not None:
                return r
    return None

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("0.0.0.0", PORT))
print(f"等待手機資料，port {PORT} ...")

first, n, t0, q = True, 0, time.time(), None
while True:
    data, addr = s.recvfrom(65535)
    n += 1
    if first:
        print("收到來自", addr)
        print("第一筆原始資料：")
        print(data.decode(errors="replace"))
        first = False
    try:
        q = find_quat(json.loads(data))
    except ValueError:
        pass
    if time.time() - t0 >= 1:
        print(f"{n} 筆/秒  quaternion = {q}")
        n, t0 = 0, time.time()
