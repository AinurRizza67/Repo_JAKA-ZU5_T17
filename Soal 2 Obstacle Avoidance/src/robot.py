"""Satu-satunya kelas yang boleh memanggil simulator (arsitektur MP3)."""
import math
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient


class Robot:
    def __init__(self, host="localhost", port=23000):
        self._client = RemoteAPIClient(host, port)
        self._sim = self._client.require("sim")

    def version(self):
        v = self._sim.getInt32Param(self._sim.intparam_program_full_version)
        return f"{v // 1000000}.{v // 10000 % 100}.{v // 100 % 100} rev{v % 100}"

    def start(self):
        self._sim.startSimulation()

    def stop(self):
        """Hentikan simulasi dan tunggu sampai benar-benar berhenti."""
        self._sim.stopSimulation()
        self._client.setStepping(False)
        batas = time.time() + 10
        while not self.stopped():
            assert time.time() < batas, "simulasi tidak mau berhenti"
            time.sleep(0.05)

    def time(self):
        return self._sim.getSimulationTime()

    # --- mode stepping: simulasi maju hanya saat step() dipanggil ---
    def set_stepping(self, aktif=True):
        self._client.setStepping(aktif)

    def step(self):
        self._client.step()

    # --- gerak ---
    def set_velocity(self, v, w):
        """v (m/s) dan w (rad/s, positif = belok kiri) ke kecepatan sudut roda."""
        if not hasattr(self, "_motors"):
            self._r = self.wheel_radius()
            self._L = self.wheel_base()
            self._motors = self._handle("leftMotor"), self._handle("rightMotor")
        wl = (v - w * self._L / 2) / self._r
        wr = (v + w * self._L / 2) / self._r
        self._sim.setJointTargetVelocity(self._motors[0], wl)
        self._sim.setJointTargetVelocity(self._motors[1], wr)

    def axle_offset(self):
        """Posisi tengah poros roda terhadap titik asal model (m)."""
        base = self._sim.getObject("/PioneerP3DX")
        kiri = self._sim.getObjectPosition(self._handle("leftMotor"), base)
        kanan = self._sim.getObjectPosition(self._handle("rightMotor"), base)
        return (kiri[0] + kanan[0]) / 2, (kiri[1] + kanan[1]) / 2

    def pose(self):
        """(x, y, theta) tengah poros roda di frame dunia."""
        if not hasattr(self, "_offset"):
            self._offset = self.axle_offset()
        m = self._sim.getObjectMatrix(self._sim.getObject("/PioneerP3DX"), -1)
        dx, dy = self._offset
        return (m[3] + m[0] * dx + m[1] * dy,
                m[7] + m[4] * dx + m[5] * dy,
                math.atan2(m[4], m[0]))

    def u_walls(self):
        """[(x, y, lebar_x, lebar_y)] dinding U, untuk grafik saja."""
        hasil = []
        for i in (1, 2, 3):
            h = self._sim.getObject(f"/DindingU{i}", {"noError": True})
            if h != -1:
                x, y, _ = self._sim.getObjectPosition(h)
                size, _pose = self._sim.getShapeBB(h)
                hasil.append((x, y, size[0], size[1]))
        return hasil

    # --- ukuran badan dan keselamatan ---
    def body_radius(self):
        """Setengah dimensi horizontal terbesar badan robot (m)."""
        size, _pose = self._sim.getShapeBB(self._sim.getObject("/PioneerP3DX"))
        return max(size[0], size[1]) / 2

    def clearance(self):
        """(jarak terdekat badan robot ke benda collidable [m], sedang menabrak?)."""
        if not hasattr(self, "_badan"):
            self._badan = self._sim.createCollection(0)
            self._sim.addItemToCollection(self._badan, self._sim.handle_tree,
                                          self._sim.getObject("/PioneerP3DX"), 0)
        tabrak = self._sim.checkCollision(self._badan, self._sim.handle_all)
        hasil = self._sim.checkDistance(self._badan, self._sim.handle_all, 0)
        kena = tabrak[0] if isinstance(tabrak, (list, tuple)) else tabrak
        return hasil[1][6], kena > 0

    # --- scene ---
    def load_scene(self, path):
        self._sim.loadScene(str(path))
        for cache in ("_motors", "_offset", "_badan"):
            self.__dict__.pop(cache, None)

    def stopped(self):
        return self._sim.getSimulationState() == self._sim.simulation_stopped

    def targets(self):
        """[(nama, x, y)] dari penanda /Target1, /Target2, ... di scene."""
        hasil = []
        for i in range(1, 21):
            h = self._sim.getObject(f"/Target{i}", {"noError": True})
            if h != -1:
                x, y, _ = self._sim.getObjectPosition(h)
                hasil.append((f"Target{i}", x, y))
        return hasil

    # --- menata skenario uji (simulasi harus berhenti, scene tidak disimpan) ---
    def place_robot(self, x, y, theta):
        """Taruh tengah poros roda di (x, y) dengan arah theta."""
        base = self._sim.getObject("/PioneerP3DX")
        z = self._sim.getObjectPosition(base)[2]
        dx, dy = self.axle_offset()
        self._sim.setObjectOrientation(base, [0, 0, theta])
        self._sim.setObjectPosition(base, [x - math.cos(theta) * dx + math.sin(theta) * dy,
                                           y - math.sin(theta) * dx - math.cos(theta) * dy, z])

    def place_object(self, path, x, y, index=0):
        """Geser benda (pot atau penanda target) tanpa mengubah tingginya."""
        h = self._sim.getObject(path, {"index": index})
        z = self._sim.getObjectPosition(h)[2]
        self._sim.setObjectPosition(h, [x, y, z])

    # --- sensor ---
    def read_sonar(self):
        """16 jarak (m); None jika tidak ada objek terdeteksi."""
        jarak = []
        for i in range(16):
            hasil = self._sim.readProximitySensor(self._handle("ultrasonicSensor", i))
            jarak.append(hasil[1] if hasil[0] > 0 else None)
        return jarak

    # --- geometri, semuanya dibaca dari scene ---
    def _handle(self, path, index=0):
        return self._sim.getObject(f"/PioneerP3DX/{path}", {"index": index})

    def wheel_radius(self):
        """Setengah dimensi terbesar bentuk roda kiri (m)."""
        motor = self._handle("leftMotor")
        wheel = self._sim.getObjectsInTree(motor, self._sim.sceneobject_shape)[0]
        size, _pose = self._sim.getShapeBB(wheel)
        return max(size) / 2

    def wheel_base(self):
        """Jarak antar pusat sendi roda kiri dan kanan (m)."""
        left = self._handle("leftMotor")
        right = self._handle("rightMotor")
        return math.dist(self._sim.getObjectPosition(left),
                         self._sim.getObjectPosition(right))

    def sonar_poses(self):
        """(x, y, arah) tiap sonar terhadap frame robot; arah = sumbu z sensor."""
        base = self._sim.getObject("/PioneerP3DX")
        dx, dy = self.axle_offset()  # asal frame robot = tengah poros roda
        poses = []
        for i in range(16):
            sensor = self._handle("ultrasonicSensor", i)
            m = self._sim.getObjectMatrix(sensor, base)
            poses.append((m[3] - dx, m[7] - dy, math.atan2(m[6], m[2])))
        return poses

    # --- hanya untuk memeriksa hasil persepsi, tidak dipakai navigasi ---
    def scene_path(self):
        return self._sim.getStringParam(self._sim.stringparam_scene_path_and_name)

    def true_obstacles(self):
        """Lingkaran pot [(x, y, r)] dan jarak sisi dalam dinding dari pusat arena."""
        pots = []
        for i in range(20):
            h = self._sim.getObject("/indoorPlant", {"index": i, "noError": True})
            if h == -1:
                break
            x, y, _ = self._sim.getObjectPosition(h)
            size, _pose = self._sim.getShapeBB(h)
            pots.append((x, y, max(size[0], size[1]) / 2))
        wall = self._sim.getObject("/DindingTimur")
        size, _pose = self._sim.getShapeBB(wall)
        return pots, self._sim.getObjectPosition(wall)[0] - size[0] / 2
