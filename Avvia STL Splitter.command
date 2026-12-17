#!/bin/bash
# Doppio clic per avviare l'interfaccia grafica di STL Splitter
cd "$(dirname "$0")"
if [ ! -x .venv/bin/python ]; then
  echo "Prima installazione: creo l'ambiente Python..."
  if command -v uv >/dev/null; then
    uv venv .venv && uv pip install --python .venv/bin/python -r requirements.txt
  else
    python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
  fi
fi
exec .venv/bin/python gui.py
