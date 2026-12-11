"""Expose a bounded JSON request for Claude to answer through a mailbox."""
import argparse
import json
import sys
import time
import uuid
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("directory", type=Path)
parser.add_argument("--timeout", type=float, default=25.)
args = parser.parse_args()
request = json.load(sys.stdin)
args.directory.mkdir(parents=True, exist_ok=True)
key = uuid.uuid4().hex
request_path = args.directory / f"{key}.request.json"
response_path = args.directory / f"{key}.response.json"
with request_path.open("x") as stream:
    json.dump(request, stream, indent=2)
print(f"Planner request saved to {request_path}", file=sys.stderr, flush=True)
end = time.monotonic() + args.timeout
while time.monotonic() < end:
    if response_path.exists():
        try:
            reply = json.loads(response_path.read_text())
        except json.JSONDecodeError:
            time.sleep(.1)
            continue
        print(json.dumps(reply))
        break
    time.sleep(.1)
else:
    raise SystemExit("Planner response timed out")
