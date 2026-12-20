#!/usr/bin/env bash
# Roda na Raspberry Pi (root) apos cada inicio do turtlebot4.service.
# 1. Reinicia zenoh_rasp: a ponte guarda o leitor do create3_republisher antigo
#    e passa a entregar cada mensagem da base duas vezes.
# 2. Se a base ficou muda, reinicia so' o aplicativo ROS dela.
set -uo pipefail
BASE=192.168.186.2
RX=/sys/class/net/usb0/statistics/rx_packets

base_silent() { # saudavel: ~1000 pacotes em 10 s; muda: menos de 10
  local a b; a=$(cat $RX) || return 1; sleep 10; b=$(cat $RX) || return 1
  echo "usb0: $((b - a)) pacotes em 10 s"; [ $((b - a)) -lt 100 ]
}

sleep "${START_DELAY:-45}"
docker restart -t 3 zenoh_rasp
sleep 15
for attempt in 1 2; do
  base_silent || { echo "Base publicando."; exit 0; }
  echo "Base muda; reiniciando o aplicativo (tentativa $attempt)."
  curl -sS -X POST --connect-timeout 5 -m 20 "http://$BASE/api/restart-app"; echo
  sleep 75
done
base_silent || { echo "Base recuperada."; exit 0; }
echo "Base continua muda."; exit 1
