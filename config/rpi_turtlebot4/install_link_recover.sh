#!/usr/bin/env bash
# Rode NA RASPBERRY PI:  bash install_link_recover.sh [--allow-dashboard-restart]
# --allow-dashboard-restart: deixa o usuario ubuntu reiniciar SOMENTE o
#   turtlebot4.service sem senha (botao "Reiniciar" do dashboard).
# Desfazer: sudo systemctl disable --now tb4-link-recover.service
#           sudo rm /etc/sudoers.d/future-lab-tb4
set -euo pipefail
cd "$(dirname "$0")"
sudo install -m 755 tb4_link_recover.sh /usr/local/bin/tb4_link_recover.sh
sudo install -m 644 tb4-link-recover.service /etc/systemd/system/tb4-link-recover.service
if [ "${1:-}" = --allow-dashboard-restart ]; then
  t=$(mktemp); echo "ubuntu ALL=(root) NOPASSWD: $(command -v systemctl) restart turtlebot4.service" > "$t"
  sudo visudo -cf "$t"; sudo install -m 440 -o root -g root "$t" /etc/sudoers.d/future-lab-tb4; rm "$t"
fi
sudo systemctl daemon-reload
sudo systemctl enable tb4-link-recover.service
sudo systemctl start --no-block tb4-link-recover.service
echo "Instalado. Acompanhe: journalctl -fu tb4-link-recover"
