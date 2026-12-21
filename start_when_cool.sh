#!/bin/bash
cd "$(dirname "$0")"; mkdir -p logs
while [ $(( $(cat /sys/class/thermal/thermal_zone*/temp | sort -n | tail -1) / 1000 )) -ge 65 ]; do sleep 10; done
echo "$(date +%T) serin, basliyor" >> logs/guard.log
./run_gazebo.sh; ./guard.sh
