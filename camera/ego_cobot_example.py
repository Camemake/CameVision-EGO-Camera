#!/usr/bin/env python3
"""Read the Hitbot. This example does not move the arm.

Controller: 192.168.58.2, XML-RPC port 20003.
Use one client. Stop the calibration host before running this file.
"""
from __future__ import annotations

from ego_hitbot import Hitbot, fault_text


def main() -> None:
    robot = Hitbot("192.168.58.2")
    info = robot.connect()
    print("joints_deg", [round(v, 3) for v in info["joints"]])
    print("flange", [round(v, 3) for v in info["flange"]])
    print("fault", info["fault"], fault_text(info["fault"]))
    print("soft_limits_deg", info["limits"])
    print("drag", robot.is_released())


if __name__ == "__main__":
    main()
