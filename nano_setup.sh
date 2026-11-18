#!/bin/bash
# One-time setup of the Jetson Nano 4 GB (JetPack 4.6.1 / L4T R32.7.1) as the
# drone's companion computer. Run on the Nano:  sudo bash ~/nano_setup.sh
# Safe to run again. Undo headless mode: sudo systemctl set-default graphical.target
set -e
if [ "$(id -u)" != 0 ] || [ -z "$SUDO_USER" ]; then
  echo "run as: sudo bash $0"; exit 1
fi

echo "== Docker without sudo for $SUDO_USER"
usermod -aG docker "$SUDO_USER"

echo "== Power mode MAXN (10 W)"
nvpmodel -m 0
nvpmodel -q | tail -1

echo "== Max clocks at every boot (jetson_clocks service)"
cat > /etc/systemd/system/jetson_clocks.service <<'EOF'
[Unit]
Description=Max Jetson clocks
After=nvpmodel.service

[Service]
Type=oneshot
ExecStart=/usr/bin/jetson_clocks

[Install]
WantedBy=multi-user.target
EOF
systemctl daemon-reload
systemctl enable --now jetson_clocks.service

echo "== 4 GB swap file (TensorRT engine builds need it; zram stays too)"
if [ ! -f /swapfile ]; then
  fallocate -l 4G /swapfile
  chmod 600 /swapfile
  mkswap /swapfile
fi
swapon /swapfile 2>/dev/null || true
grep -q '^/swapfile' /etc/fstab || echo '/swapfile none swap sw 0 0' >> /etc/fstab

echo "== Boot without the desktop (frees ~1.3 GB RAM)"
systemctl set-default multi-user.target

echo
free -h
echo
echo "Done. Reboot to apply headless mode and the docker group:  sudo reboot"
