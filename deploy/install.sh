#!/bin/sh
# Run as root (or via sudo sh install.sh) on the Raspberry Pi.
set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
DEST=/opt/lekiwi

echo "[lekiwi-install] installing into $DEST"
mkdir -p "$DEST/www" "$DEST/tests"

systemctl stop lekiwi.service 2>/dev/null || true
rm -f "$DEST/lekiwi-server"
cp "$SCRIPT_DIR/lekiwi-server" "$DEST/lekiwi-server"
chmod 755 "$DEST/lekiwi-server"
cp -R "$SCRIPT_DIR/www/." "$DEST/www/"

if [ -d "$SCRIPT_DIR/tests" ]; then
  cp -R "$SCRIPT_DIR/tests/." "$DEST/tests/"
  chmod 755 "$DEST/tests/test_"* 2>/dev/null || true
fi

cp "$SCRIPT_DIR/99-lekiwi.rules" /etc/udev/rules.d/99-lekiwi.rules
cp "$SCRIPT_DIR/lekiwi.service" /etc/systemd/system/lekiwi.service

# Allow non-root dialout users (e.g. pi) to read/write serial.
if command -v groupadd >/dev/null 2>&1; then
  getent group dialout >/dev/null || groupadd dialout
fi
# Add all non-root regular users with home dirs to dialout (best-effort).
for u in pi ubuntu debian; do
  if id "$u" >/dev/null 2>&1; then
    usermod -aG dialout "$u" 2>/dev/null || true
  fi
done

for u in duino; do
  if id "$u" >/dev/null 2>&1; then
    usermod -aG dialout "$u" 2>/dev/null || true
  fi
done

udevadm control --reload-rules || true
udevadm trigger --subsystem-match=tty --action=add || true
udevadm settle || true

systemctl daemon-reload
systemctl enable lekiwi.service
systemctl restart lekiwi.service

sleep 3
systemctl --no-pager --full status lekiwi.service | head -n 15 || true
ls -l /dev/lekiwi /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || true
echo "[lekiwi-install] done. Open http://$(hostname -I 2>/dev/null | awk '{print $1}'):8080/"
