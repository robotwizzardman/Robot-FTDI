#!/bin/bash
# Instalacja Robot-FTDI na Linuksie:
#   1) regula udev dla FT232H (make udev, pyta o haslo sudo),
#   2) budowanie programu (make),
#   3) skrot na pulpicie.
# Uruchomienie: bash tools/linux/install.sh

set -e

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$REPO_DIR"

echo "== Regula udev =="
make udev

echo "== Budowanie =="
make

echo "== Skrot na pulpicie =="
DESKTOP_DIR="$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")"
SHORTCUT="$DESKTOP_DIR/robot_ftdi.desktop"

cat > "$SHORTCUT" <<EOF
[Desktop Entry]
Type=Application
Name=Robot FTDI
Comment=Sterowanie glowa robota
Path=$REPO_DIR
Exec=$REPO_DIR/robot_ftdi
Icon=$REPO_DIR/assets/images/glowa_iso.png
Terminal=false
EOF

chmod +x "$SHORTCUT"
# GNOME uruchamia skrot z pulpitu dopiero po oznaczeniu go jako zaufany.
gio set "$SHORTCUT" metadata::trusted true 2>/dev/null || true

echo "Gotowe. Odlacz i podlacz FT232H, potem uruchom skrot \"Robot FTDI\" z pulpitu."
