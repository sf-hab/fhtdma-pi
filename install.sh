#!/bin/bash
# Installs the FH-TDMA LoRa bridge as a service on Raspberry Pi OS (Pi 4 or Pi 5).
# Run from the repository folder:  ./install.sh
set -e
DIR="$(cd "$(dirname "$0")" && pwd)"
U="${SUDO_USER:-$USER}"
echo "Installing for user $U from $DIR"
sudo apt-get update
sudo apt-get install -y python3-serial
sudo usermod -aG dialout "$U"
sudo mkdir -p /var/log/fhbridge
sudo chown "$U" /var/log/fhbridge
if [ ! -f /etc/fhbridge.conf ]; then
  sudo cp "$DIR/systemd/fhbridge.conf" /etc/fhbridge.conf
  echo "Created /etc/fhbridge.conf: edit --node, --name and --peer there."
else
  echo "Keeping the existing /etc/fhbridge.conf"
fi
sed -e "s|__USER__|$U|" -e "s|__DIR__|$DIR|" "$DIR/systemd/fhbridge.service" | sudo tee /etc/systemd/system/fhbridge.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable fhbridge
echo
echo "Serial ports of connected nodes:"
ls -l /dev/serial/by-path/ 2>/dev/null || echo "  (none found: plug in a node)"
echo "Use the by-path name in --node (Heltec boards share one by-id name)."
echo
echo "Next: sudo nano /etc/fhbridge.conf, then sudo systemctl restart fhbridge"
echo "Watch it with: journalctl -u fhbridge -f"
