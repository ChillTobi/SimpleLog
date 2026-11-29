#!/usr/bin/env bash
cd "$(dirname "$0")"
if [ -x ".venv/bin/python" ]; then
    exec .venv/bin/python SimpleLog.py "$@"
fi
echo "[info] .venv not found - using the system Python. Create it with: python3 build.py --venv"
exec python3 SimpleLog.py "$@"
