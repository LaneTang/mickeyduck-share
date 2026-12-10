#!/bin/sh
# Start the bench dashboard on the Pi (host, not docker: it needs I2C, camera and ~/tof_venv).
# Restarts on crash and waits for the Tailscale IP after a reboot.
cd "$(dirname "$0")"
pkill -f "servo_dash/server.py" 2>/dev/null; sleep 1
while true; do
  ~/tof_venv/bin/python "$PWD/server.py" --host 100.71.225.97 --port 8080 >> server.log 2>&1
  sleep 5
done
