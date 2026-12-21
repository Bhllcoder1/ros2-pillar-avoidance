#!/bin/bash
# Sicaklik bekcisi: art arda 3 okuma >=92C olursa simulasyonu durdurur (tek sicramayi yok sayar).
cd "$(dirname "$0")"
n=0
while true; do
  T=$(( $(cat /sys/class/thermal/thermal_zone*/temp | sort -n | tail -1) / 1000 ))
  if [ "$T" -ge 92 ]; then n=$((n+1)); else n=0; fi
  if [ "$n" -ge 3 ]; then echo "$(date +%T) ${T}C x3 -> durduruldu" >> logs/guard.log; ./run_gazebo.sh stop; exit; fi
  sleep 2
done
