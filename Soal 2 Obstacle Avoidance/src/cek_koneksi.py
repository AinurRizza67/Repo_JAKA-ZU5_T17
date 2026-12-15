"""Tahap 0: pastikan Python bisa start dan stop simulasi."""
import time

from robot import Robot

robot = Robot()
print("CoppeliaSim", robot.version())
robot.start()
time.sleep(2)
print(f"Waktu simulasi: {robot.time():.2f} s")
robot.stop()
print("OK")
