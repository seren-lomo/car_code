#!/usr/bin/env python3
"""Run one 1 m straight-line chassis test after a physical KEY press."""

import argparse
import math
import sys
import time

from route_client import Client, Rejected


TARGET_MM = 1000


def start_after_key(client, route_id):
    deadline = time.monotonic() + 10
    while True:
        try:
            return client.start(route_id)
        except Rejected as error:
            if (error.code != 7 or error.status["state_name"] != "READY" or
                    error.status["route_id"] != route_id or time.monotonic() >= deadline):
                raise
            time.sleep(0.05)


def run_test(client, rpm):
    current = client.status()
    if current["state_name"] in ("RUNNING", "WAIT_WORK"):
        raise RuntimeError("底盘正在执行其他路线")
    route_id = max(int(time.time()), current["route_id"] + 1)
    route = {
        "route_id": route_id,
        "initial_pose": {"x_mm": 0, "y_mm": 0, "yaw_deg": 0},
        "points": [{"x_mm": TARGET_MM, "y_mm": 0, "yaw_deg": 0,
                    "move_rpm": rpm, "work_id": 0}],
    }

    print(f"请按下并松开 KEY0 或 KEY1，车辆将以 {rpm} RPM 为上限前进 1 米。", flush=True)
    signal = client.wait_start_area(timeout=60)
    client.upload(route, start_request_id=signal["request_id"])
    started = False
    try:
        start_after_key(client, route_id)
        started = True
        deadline = time.monotonic() + max(60, 600 / rpm)
        while time.monotonic() < deadline:
            status = client.status()
            if status["route_id"] != route_id:
                raise RuntimeError("测试路线已被替换或 STM32 已重启")
            if status["state_name"] in ("DONE", "STOPPED", "FAULT"):
                return status
            if status["state_name"] != "RUNNING":
                raise RuntimeError(f"测试路线进入意外状态 {status['state_name']}")
            time.sleep(0.1)
        raise TimeoutError("底盘未在测试时限内到达终点")
    except (Exception, KeyboardInterrupt) as error:
        if not started and isinstance(error, Rejected):
            raise
        # Scope STOP to this test even if the START acknowledgment was lost.
        try:
            client.stop(route_id)
        except Exception as stop_error:
            print(f"未能确认测试路线已停止，请同时按下 KEY0 和 KEY1。{stop_error}",
                  file=sys.stderr)
        raise


def report(status):
    print(f"目标前进 {TARGET_MM} mm，电控估计前进 {status['x_mm']} mm，"
          f"横向偏移 {status['y_mm']:+d} mm，航向偏差 {status['yaw_deg']:+.2f}°。")
    if not sys.stdin.isatty():
        return
    measured = input("沿起始前进方向量同一车体标记点的位移，输入实测毫米数（回车跳过）> ").strip()
    if measured:
        distance = float(measured)
        if not math.isfinite(distance) or distance < 0:
            raise ValueError("实测距离必须是非负有限数值")
        print(f"实测前进 {distance:g} mm，距 1 米的误差 {distance - TARGET_MM:+g} mm"
              "（正数为走远，负数为走短）。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/serial0", help="serial port (115200 baud)")
    parser.add_argument("--rpm", type=int, default=30, help="waypoint speed limit (default: 30)")
    args = parser.parse_args()
    if not 1 <= args.rpm <= 120:
        parser.error("--rpm must be between 1 and 120")

    try:
        import serial

        with serial.Serial(args.port, 115200, timeout=0.05, write_timeout=1) as port:
            status = run_test(Client(port), args.rpm)
        if status["state_name"] != "DONE":
            raise RuntimeError(f"测试未完成，底盘反馈 {status}")
        report(status)
    except KeyboardInterrupt:
        return 130
    except (EOFError, ImportError, OSError, RuntimeError, ValueError) as error:
        print(f"测试出错。{error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
