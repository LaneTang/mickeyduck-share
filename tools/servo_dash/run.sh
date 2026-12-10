#!/bin/sh
# Start the dashboard with auto-restart. Only one copy runs: a second start exits at once.
# Stop it with ./stop.sh.
cd "$(dirname "$0")"
exec 9>.run.lock
if ! flock -n 9; then echo "servo_dash already running (./stop.sh to stop)"; exit 0; fi
echo $$ > .run.pid
pkill -f "servo_dash/server[.]py" 2>/dev/null; sleep 1
while true; do
  ~/tof_venv/bin/python "$PWD/server.py" --host 100.71.225.97 --port 8080 >> server.log 2>&1 9>&-
  sleep 5
done
