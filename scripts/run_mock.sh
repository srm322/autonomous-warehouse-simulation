#!/usr/bin/env bash
# Start the mock PLC (Modbus TCP server) in WSL.
# Godot on Windows connects to 127.0.0.1:5020 through WSL localhost forwarding.
# Extra arguments are passed through, e.g.  scripts/run_mock.sh --port 5021 -v
set -euo pipefail
cd "$(dirname "$0")/../python"
exec uv run python -m mock_plc.server "$@"
