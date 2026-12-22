#!/usr/bin/env bash
# agv-usb-link kullanici servisini kurar ve baslatir. sudo ile CALISTIRMAYIN.
# Once (bir kez): sudo apt install adb
set -eu

[[ $EUID -ne 0 ]] || { echo "sudo kullanmadan, kendi kullanicinizla calistirin." >&2; exit 1; }
command -v adb >/dev/null || { echo "Once adb kurun: sudo apt install adb" >&2; exit 1; }

script="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)/agv_usb_link.sh"
unit_dir="$HOME/.config/systemd/user"
mkdir -p "$unit_dir"

cat >"$unit_dir/agv-usb-link.service" <<UNIT
[Unit]
Description=AGV tablet USB baglantisi (adb reverse)

[Service]
ExecStart=/usr/bin/env bash "$script"
Restart=always
RestartSec=5

[Install]
WantedBy=default.target
UNIT

systemctl --user daemon-reload
systemctl --user enable agv-usb-link.service
systemctl --user restart agv-usb-link.service

echo "Kuruldu. Durum : systemctl --user status agv-usb-link"
echo "Gunluk         : journalctl --user -u agv-usb-link -f"
if [[ "$(loginctl show-user "$USER" -p Linger --value 2>/dev/null)" != "yes" ]]; then
  echo "Oturum acilmadan da (acilista) calissin isterseniz: sudo loginctl enable-linger $USER"
fi
