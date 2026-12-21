#!/usr/bin/env bash
# Descarga la última versión desde el repositorio git y actualiza las dependencias.
set -e
DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$DIR"
git pull --ff-only
if [ -x "$DIR/.venv/bin/pip" ]; then
    "$DIR/.venv/bin/pip" install -q -r requirements.txt
    "$DIR/.venv/bin/python" "$DIR/aligerar.py" || true
else
    bash "$DIR/instalar.sh"
fi
echo "CutCAM actualizado."
