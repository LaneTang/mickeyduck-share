#!/usr/bin/env python3
"""Print VL53L0X distances from the Pi's GPIO I2C bus (pins 3/5, address 0x29).

Setup once on the Pi:
    python3 -m venv ~/tof_venv
    ~/tof_venv/bin/pip install adafruit-circuitpython-vl53l0x adafruit-blinka "gpiod>=2.2.2,<3"
Run:
    ~/tof_venv/bin/python ~/tof_test.py [count]

8190/8191 mm means no target in range (beyond ~2 m, or the lens is covered).
"""
import sys
import time

import adafruit_vl53l0x
import board
import busio

count = int(sys.argv[1]) if len(sys.argv) > 1 else 20
tof = adafruit_vl53l0x.VL53L0X(busio.I2C(board.SCL, board.SDA))
for _ in range(count):
    mm = tof.range
    print("no target" if mm >= 8190 else f"{mm} mm", flush=True)
    time.sleep(0.25)
