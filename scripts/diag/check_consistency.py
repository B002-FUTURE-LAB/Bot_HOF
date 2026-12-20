#!/usr/bin/env python3
"""Mede a consistencia dos dados do TurtleBot 4 recebidos no PC. Somente leitura.

  source turtlebot4_jazzy/setup.bash
  python3 turtlebot4_jazzy/scripts/diag/check_consistency.py [segundos]
"""
import sys
import time

import rclpy
from irobot_create_msgs.msg import DockStatus
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, CompressedImage, LaserScan

CAMERA = "/oakd/rgb/preview/image_raw/compressed"

# topico: (tipo, taxa minima em Hz, maior intervalo aceito em s)
CHECKS = {
    "/odom": (Odometry, 10.0, 1.0),
    "/scan": (LaserScan, 6.0, 1.0),
    "/dock_status": (DockStatus, 0.5, 4.0),
    "/battery_state": (BatteryState, 0.1, 15.0),
    CAMERA: (CompressedImage, 2.0, 3.0),
}


def main() -> int:
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 40.0
    rclpy.init()
    node = rclpy.create_node("tb4_check_consistency")
    stamps = {t: [] for t in CHECKS}
    docked = []
    node.create_subscription(
        DockStatus, "/dock_status", lambda m: docked.append(m.is_docked),
        qos_profile_sensor_data)
    for topic, (kind, _, _) in CHECKS.items():
        node.create_subscription(
            kind, topic, lambda _m, t=topic: stamps[t].append(time.monotonic()),
            qos_profile_sensor_data)
    warm = time.monotonic() + 5.0  # descoberta nao conta como falha
    while time.monotonic() < warm:
        rclpy.spin_once(node, timeout_sec=0.1)
    for values in stamps.values():
        values.clear()
    start = time.monotonic()
    while time.monotonic() < start + secs:
        rclpy.spin_once(node, timeout_sec=0.1)
    end = time.monotonic()
    ok = True
    for topic, (_, min_hz, max_gap) in CHECKS.items():
        if docked and docked[-1] and not stamps[topic] and topic in ("/scan", CAMERA):
            print(f"--    {topic:40} desligado na dock (economia de energia)")
            continue
        seen = [start, *stamps[topic], end]
        gap = max(b - a for a, b in zip(seen, seen[1:]))
        hz = len(stamps[topic]) / (end - start)
        good = hz >= min_hz and gap <= max_gap
        ok &= good
        print(f"{'OK   ' if good else 'FALHA'} {topic:40} {hz:5.1f} Hz (min {min_hz})  "
              f"maior pausa {gap:4.1f}s (max {max_gap})")
    print("RESULTADO:", "CONSISTENTE" if ok else "INCONSISTENTE")
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
