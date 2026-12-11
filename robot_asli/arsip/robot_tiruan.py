# Robot tiruan untuk latihan tanpa robot asli: JSON 10000/10001 + Modbus TCP FC04 di 127.0.0.1 (port PORT_MODBUS). Jalankan: py -3.12 robot_tiruan.py, lalu di UI isi IP 127.0.0.1
import socket, threading, json, time, struct, math, sys
sys.path.insert(0, __import__("os").path.join(__import__("os").path.dirname(__import__("os").path.abspath(__file__)), ".."))
import skenario_kontrol as k

q = [0.0, 90.0, -90.0, 90.0, 90.0, 0.0]
target = list(q); speed = 10.0; lock = threading.Lock()
DH = [[-0.04592, 90.0116, -0.27178, 0.06422, 89.99325, -90.00155],
      [-0.06657, 0.32016, 430.5155, 368.7114, 0.33378, 0.09325],
      [119.6495, 0.0, 0.0, -114.2421, 113.7101, 107.567], [0.0] * 6]
qdot = [0.0] * 6

def sim():
    global qdot
    while True:
        with lock:
            for i in range(6):
                d = target[i] - q[i]; st = speed * 0.02
                mv = max(-st, min(st, d)); q[i] += mv; qdot[i] = mv / 0.02
        time.sleep(0.02)

def inpos(): return all(abs(a - b) < 1e-6 for a, b in zip(q, target))

def status_server():
    srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); srv.bind(("127.0.0.1", 10000)); srv.listen()
    while True:
        cn, _ = srv.accept()
        def run(cn):
            try:
                while True:
                    md = [0, 0, 30.0, 100.0, 2.0, [[1.0, 48.0, 35.0 + j, 10.0] + [0] * 5 + [round(3 * math.sin(math.radians(q[j])) + j, 3)] + [0, 0] for j in range(6)]]
                    cn.sendall(json.dumps({"joint_actual_position": q, "monitor_data": md, "powered_on": 1, "enabled": 1}).encode())
                    time.sleep(0.5)
            except OSError: pass
        threading.Thread(target=run, args=(cn,), daemon=True).start()

def cmd_server():
    global speed
    srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); srv.bind(("127.0.0.1", 10001)); srv.listen()
    while True:
        cn, _ = srv.accept()
        def run(cn):
            global speed
            try:
                while True:
                    m = cn.recv(4096)
                    if not m: break
                    c = json.loads(m); n = c["cmdName"]; r = {"errorCode": "0", "errorMsg": "", "cmdName": n}
                    with lock:
                        if n == "get_dh_param": r["dh_param"] = DH
                        elif n == "get_joint_pos": r["joint_pos"] = list(q)
                        elif n == "joint_move":
                            p = c["jointPosition"]; speed = c["speed"]
                            for i in range(6): target[i] = q[i] + p[i] if c["relFlag"] else p[i]
                        elif n == "stop_program":
                            target[:] = q
                    print("CMD", n, c.get("jointPosition", ""))
                    cn.sendall(json.dumps(r).encode())
            except OSError: pass
        threading.Thread(target=run, args=(cn,), daemon=True).start()

def regs():
    with lock:
        T = k.frame(q)[6]
        R = T[:3, :3]
        ry = math.degrees(math.asin(-R[2, 0])); rx = math.degrees(math.atan2(R[2, 1], R[2, 2])); rz = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        tcp = list(T[:3, 3]) + [rx, ry, rz]
        r = [0] * 200
        def i32(a, v): r[a - 300:a - 298] = struct.unpack(">HH", struct.pack(">i", int(v)))
        def f32(a, v): r[a - 300:a - 298] = struct.unpack(">HH", struct.pack(">f", v))
        for j in range(6):
            f32(304 + 2 * j, 48.0); f32(316 + 2 * j, 35.0 + j)
            f32(358 + 2 * j, 0.5 + abs(qdot[j]) * 0.1 + 0.2 * j)
            f32(382 + 2 * j, q[j]); f32(394 + 2 * j, qdot[j]); f32(406 + 2 * j, tcp[j]); f32(430 + 2 * j, 0.0)
        r[455 - 300] = 0; r[456 - 300] = 1; r[457 - 300] = 1; r[459 - 300] = 1 if inpos() else 0
        return r

def modbus_server():
    srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); srv.bind(("127.0.0.1", k.PORT_MODBUS)); srv.listen()
    while True:
        cn, _ = srv.accept()
        def run(cn):
            try:
                while True:
                    h = cn.recv(12)
                    if len(h) < 12: break
                    tid, pid, ln, uid, fc, addr, cnt = struct.unpack(">HHHBBHH", h)
                    data = regs()[addr - 300: addr - 300 + cnt]
                    pdu = struct.pack(">BB", fc, 2 * cnt) + struct.pack(">%dH" % cnt, *data)
                    cn.sendall(struct.pack(">HHHB", tid, 0, len(pdu) + 1, uid) + pdu)
            except OSError: pass
        threading.Thread(target=run, args=(cn,), daemon=True).start()

k.set_dh(DH)
for f in (sim, status_server, cmd_server, modbus_server): threading.Thread(target=f, daemon=True).start()
print("mock siap"); sys.stdout.flush()
while True: time.sleep(1)
