#!/bin/bash
cd "$(dirname "$0")"
export MAMBA_ROOT_PREFIX=$PWD/mamba; eval "$(./bin/micromamba shell hook -s bash)"; micromamba activate ros_jazzy; source install/setup.bash
export ROS_DOMAIN_ID=43 GZ_PARTITION=t1
until grep -q "serin" logs/guard.log 2>/dev/null; do sleep 3; done
until timeout 5 ros2 topic echo /odom --once >/dev/null 2>&1; do sleep 3; done
sleep 8
python3 rec_combo.py > logs/combo.out 2>&1
