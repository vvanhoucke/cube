#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

NO_OPEN=0
PORT="${PORT:-8080}"
EXTRA_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-open)
      NO_OPEN=1
      shift
      ;;
    --port)
      if [[ $# -lt 2 ]]; then
        echo "Error: --port requires a value" >&2
        exit 2
      fi
      PORT="$2"
      shift 2
      ;;
    --port=*)
      PORT="${1#--port=}"
      shift
      ;;
    *)
      EXTRA_ARGS+=("$1")
      shift
      ;;
  esac
done

make all

SERVER_PID=""
cleanup() {
  if [[ -n "$SERVER_PID" ]] && kill -0 "$SERVER_PID" 2>/dev/null; then
    kill -TERM "$SERVER_PID" 2>/dev/null || true
    wait "$SERVER_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

if [[ ${#EXTRA_ARGS[@]} -gt 0 ]]; then
  ./build/cube_juggle --port "$PORT" "${EXTRA_ARGS[@]}" &
else
  ./build/cube_juggle --port "$PORT" &
fi
SERVER_PID=$!

URL="http://127.0.0.1:${PORT}"
READY=0
for _ in $(seq 1 100); do
  if ! kill -0 "$SERVER_PID" 2>/dev/null; then
    wait "$SERVER_PID" || exit $?
    exit 1
  fi
  if command -v curl >/dev/null 2>&1; then
    if curl -sf "${URL}/api/telemetry" >/dev/null 2>&1; then
      READY=1
      break
    fi
  else
    if python3 -c "import urllib.request; urllib.request.urlopen('${URL}/api/telemetry', timeout=0.5).read()" >/dev/null 2>&1; then
      READY=1
      break
    fi
  fi
  sleep 0.1
done

if [[ "$READY" -ne 1 ]]; then
  echo "Error: cube_juggle HTTP server did not become ready at ${URL}" >&2
  exit 1
fi

if [[ "$NO_OPEN" -eq 0 ]] && [[ "$(uname -s)" == "Darwin" ]]; then
  open "$URL" >/dev/null 2>&1 || true
fi

wait "$SERVER_PID"
