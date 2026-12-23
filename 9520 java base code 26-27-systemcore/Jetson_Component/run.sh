#!/usr/bin/env bash
# Run in the foreground (testing). Use scripts/install.sh for a boot service.
cd "$(dirname "$0")"
PY=python3; [[ -x .venv/bin/python ]] && PY=.venv/bin/python
exec "$PY" -m jetson_vision "$@"
