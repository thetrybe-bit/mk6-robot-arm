#!/bin/zsh
# Auto-starts Project MK-VI Console (if not already running) and opens it straight into PS5 Cockpit Mode (?ps5=1).
set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
APP_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
PY="/Users/thetrybe/miniconda/bin/python3"
if [[ ! -x "$PY" ]]; then
  PY="$(command -v python3)"
fi

cd "$APP_DIR" || exit 1

RESULT=$("$PY" - << 'EOF'
import json, socket, urllib.request

for p in range(8765, 8786):
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{p}/api/state", timeout=0.35) as r:
            if r.status == 200:
                data = json.loads(r.read().decode("utf-8"))
                if isinstance(data, dict) and "mode" in data and "telemetry" in data:
                    print(f"RUNNING:{p}")
                    raise SystemExit(0)
    except SystemExit:
        raise
    except Exception:
        pass

for p in range(8765, 8786):
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        if s.connect_ex(("127.0.0.1", p)) != 0:
            print(f"FREE:{p}")
            raise SystemExit(0)

print("NONE")
EOF
)

if [[ "$RESULT" == RUNNING:* ]]; then
  PORT="${RESULT#RUNNING:}"
  open "http://127.0.0.1:$PORT/?ps5=1"
  exit 0
elif [[ "$RESULT" == FREE:* ]]; then
  PORT="${RESULT#FREE:}"
  nohup "$PY" "$APP_DIR/server.py" --port "$PORT" --no-browser >/tmp/mk6_ps5_console.log 2>&1 </dev/null &
  for _ in $(seq 1 25); do
    if "$PY" -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:$PORT/api/state', timeout=0.3)" >/dev/null 2>&1; then
      break
    fi
    sleep 0.2
  done
  open "http://127.0.0.1:$PORT/?ps5=1"
  exit 0
fi

exit 1
