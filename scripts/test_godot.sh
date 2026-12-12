#!/usr/bin/env bash
# End-to-end check from WSL: start the mock PLC, then run Godot (Windows, headless)
# against it: the Modbus client test, then the plant autotest
# (reset, start, run until a full cart ships, e-stop, robot vacuum loss and cell recovery, injected jam).
#
# GODOT  Windows console exe, as a WSL path (default: Godot 4.7.2 under C:\Users\<you>\Tools)
# GODOT_PROJECT  Windows path of the Godot project (godot/ is bind-mounted from there)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
WINUSER="$(cmd.exe /c 'echo %USERNAME%' 2>/dev/null | tr -d '\r')"
GODOT="${GODOT:-/mnt/c/Users/$WINUSER/Tools/Godot/4.7.2/Godot_v4.7.2-stable_win64_console.exe}"
GODOT_PROJECT="${GODOT_PROJECT:-C:/Users/$WINUSER/AmazonWareHouse/godot}"
PORT="${PORT:-5030}"

cd "$ROOT/python"
uv run python -m mock_plc.server --port "$PORT" >/tmp/mock_plc_test.log 2>&1 &
MOCK=$!
trap 'kill $MOCK 2>/dev/null || true' EXIT
sleep 3

"$GODOT" --headless --path "$GODOT_PROJECT" --import >/dev/null 2>&1 || true
echo "== Modbus client test"
timeout 120 "$GODOT" --headless --path "$GODOT_PROJECT" --script res://tests/test_modbus_client.gd -- --port="$PORT" | tr -d '\r' | grep -E "ok|FAIL|RESULT"
echo "== Plant autotest"
timeout 300 "$GODOT" --headless --path "$GODOT_PROJECT" -- --autotest --port="$PORT" | tr -d '\r' | grep -E "AUTOTEST|fault|OVERLAP|WRONG|Merge"
