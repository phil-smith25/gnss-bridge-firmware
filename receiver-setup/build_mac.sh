#!/bin/sh
# Builds a standalone macOS executable: dist/gnss_setup
set -e
cd "$(dirname "$0")"
python3 -m venv .venv
.venv/bin/pip install --quiet pyserial pyinstaller
.venv/bin/pyinstaller --onefile --name gnss_setup --clean --noconfirm gnss_setup.py
echo "Built dist/gnss_setup"
