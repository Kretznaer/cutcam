#!/usr/bin/env bash
# Instalador de CutCAM para Linux (Ubuntu, Linux Mint, Debian, Fedora...)
# Uso:  bash instalar.sh
set -e
DIR="$(cd "$(dirname "$0")" && pwd)"
echo "== Instalando CutCAM en $DIR =="

# 1. Paquetes del sistema (venv y librerías que Qt necesita para mostrar ventanas)
if command -v apt-get >/dev/null; then
    sudo apt-get update
    sudo apt-get install -y python3 python3-venv python3-pip \
        libxcb-xinerama0 libxcb-cursor0 libxkbcommon-x11-0 || true
elif command -v dnf >/dev/null; then
    sudo dnf install -y python3 python3-pip xcb-util-cursor || true
fi

# 2. Entorno virtual propio (no toca el Python del sistema)
python3 -m venv "$DIR/.venv"
"$DIR/.venv/bin/pip" install --upgrade pip
"$DIR/.venv/bin/pip" install -r "$DIR/requirements.txt"
"$DIR/.venv/bin/python" "$DIR/aligerar.py" || true

# 3. Lanzador
cat > "$DIR/cutcam.sh" <<EOF
#!/usr/bin/env bash
exec "$DIR/.venv/bin/python" "$DIR/cutcam.py" "\$@"
EOF
chmod +x "$DIR/cutcam.sh"
rm -f "$DIR/laserpy.sh"

# 4. Acceso en el menú de aplicaciones
mkdir -p "$HOME/.local/share/applications"
rm -f "$HOME/.local/share/applications/laserpy.desktop"
cat > "$HOME/.local/share/applications/cutcam.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=CutCAM
Comment=CAM y control para corte y grabado láser (GRBL)
Exec=$DIR/cutcam.sh %F
Icon=applications-graphics
Terminal=false
Categories=Graphics;Engineering;
MimeType=image/svg+xml;application/pdf;image/png;image/jpeg;
EOF

# 5. Permiso para usar el puerto USB del láser
if ! id -nG "$USER" | grep -qw dialout; then
    sudo usermod -aG dialout "$USER"
    echo ""
    echo "** Se agregó tu usuario al grupo 'dialout'. CIERRA SESIÓN Y VUELVE A ENTRAR"
    echo "   (o reinicia) para poder conectar el láser. **"
fi

echo ""
echo "Listo. Abre CutCAM desde el menú de aplicaciones o con: $DIR/cutcam.sh"
