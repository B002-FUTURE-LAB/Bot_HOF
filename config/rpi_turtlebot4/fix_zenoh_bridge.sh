#!/usr/bin/env bash
# Rode NA RASPBERRY PI do TurtleBot 4, com o robo na dock:
#   bash fix_zenoh_bridge.sh
# 1. Desativa a ponte antiga (zenoh-bridge.service), que disputa os mesmos
#    topicos com zenoh_rasp/zenoh_base. Nada e' apagado; para reverter:
#    sudo systemctl enable --now zenoh-bridge.service
# 2. Reinicia somente o aplicativo ROS da Create 3 (nao desliga a base).
# 3. Mede se a base voltou a publicar.
set -euo pipefail
BASE=192.168.186.2

echo "[1/3] Desativando a ponte antiga..."
sudo systemctl disable --now zenoh-bridge.service
for c in zenoh_rasp zenoh_base; do
  [ "$(sudo docker inspect -f '{{.State.Running}}' "$c")" = true ] || { echo "ERRO: container $c parado"; exit 1; }
done

echo "[2/3] Reiniciando o aplicativo da Create 3..."
curl -sS -X POST --connect-timeout 5 -m 20 "http://$BASE/api/restart-app"; echo

echo "[3/3] Aguardando odometria da base (ate 2 min)..."
set +u; source /opt/ros/jazzy/setup.bash; set -u
unset ROS_DISCOVERY_SERVER
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_SUPER_CLIENT=False
odom() { # dominio, xml, topico
  ROS_DOMAIN_ID=$1 CYCLONEDDS_URI=file://$2 timeout 12 ros2 topic echo --once "$3" \
    nav_msgs/msg/Odometry --qos-reliability best_effort 2>/dev/null | grep -q frame_id
}
for _ in $(seq 1 10); do
  if odom 1 "$HOME/zenoh/base.xml" /_do_not_use/odom; then
    echo "OK: a base publica (dominio 1)."
    if odom 0 "$HOME/zenoh/rasp.xml" /odom; then echo "OK: /odom atravessa a ponte (dominio 0)."; exit 0; fi
    echo "FALHA: a base publica, mas /odom nao chega ao dominio 0."; exit 2
  fi
done
echo "FALHA: a base continua muda."; exit 1
