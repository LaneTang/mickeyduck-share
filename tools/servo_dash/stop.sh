#!/bin/sh
# Stop the dashboard loop started by run.sh, then the server itself.
cd "$(dirname "$0")"
[ -f .run.pid ] && kill "$(cat .run.pid)" 2>/dev/null && rm -f .run.pid
pkill -f "servo_dash/server[.]py" 2>/dev/null
sleep 1
pgrep -f "servo_dash/server[.]py" >/dev/null && echo "server still running" || echo "servo_dash stopped"
