#!/bin/bash
# Double-click to start the hotend test bench. Close the window to stop it.
cd "$(dirname "$0")" || exit 1
PY="./klippy-env/bin/python"

# Klipper's host software is not kept in this repository. Fetch the exact
# version the bench and firmware.bin were built against.
KLIPPER_REV="716ec7c2d468b5eb402028cba7104afe3033db10"
if [ ! -f klipper/klippy/klippy.py ]; then
  echo "Downloading Klipper (first run only, needs internet)..."
  rm -rf klipper
  git init -q klipper \
    && git -C klipper fetch -q --depth 1 https://github.com/Klipper3d/klipper.git "$KLIPPER_REV" \
    && git -C klipper checkout -q FETCH_HEAD \
    || { rm -rf klipper; read -r -p "Could not download Klipper. Press Return to close." _; exit 1; }
fi

if ! "$PY" -c "import cffi, greenlet, jinja2, serial" >/dev/null 2>&1; then
  echo "Setting up Python for Klipper (first run only, needs internet)..."
  SYSPY="$(command -v python3)"
  if [ -z "$SYSPY" ]; then
    echo "python3 was not found on this Mac. Install it (e.g. 'brew install python') and try again."
    read -r -p "Press Return to close." _; exit 1
  fi
  rm -rf klippy-env
  "$SYSPY" -m venv klippy-env || { read -r -p "Could not create the Python environment. Press Return to close." _; exit 1; }
  "$PY" -m pip install -q --no-cache-dir "greenlet==3.3.2" "cffi==2.1.1" "Jinja2==2.11.3" "markupsafe==1.1.1" "pyserial==3.4" \
    || { read -r -p "Could not install Klipper's Python packages. Press Return to close." _; exit 1; }
fi

# Keep the Mac awake while the bench runs: if it sleeps, the board loses its
# host and (safely) shuts the heater down.
caffeinate -i -w $$ &

exec "$PY" bench/server.py "$@"
