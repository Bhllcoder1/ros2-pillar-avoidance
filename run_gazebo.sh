#!/bin/bash
# Gazebo parkur + tek robot (kamera+lidar) + kacinma. Kapatmak icin: ./run_gazebo.sh stop
cd "$(dirname "$0")"
export MAMBA_ROOT_PREFIX=$PWD/mamba
eval "$(./bin/micromamba shell hook -s bash)"; micromamba activate ros_jazzy
source install/setup.bash
export ROS_DOMAIN_ID=43 GZ_PARTITION=t1 LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb
if [ "$1" = stop ]; then
  for p in "gz sim" parameter_bridge avoid_node rqt_image_view; do pkill -f "$p"; done; exit 0
fi
L=logs; mkdir -p $L
read SX SY < gz/spawn.txt
setsid nohup nice -n 10 taskset -c 0-3 gz sim -s -r --render-engine ogre gz/parkur_ogre1.sdf > $L/gz_server.log 2>&1 &
sleep 8
setsid nohup ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock /cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist /odom@nav_msgs/msg/Odometry[gz.msgs.Odometry /scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan /camera@sensor_msgs/msg/Image[gz.msgs.Image > $L/bridge.log 2>&1 &
setsid nohup ros2 run swarm_sim avoid_node --ros-args -p use_sim_time:=true -p start_x:=$SX -p start_y:=$SY > $L/avoid.log 2>&1 &
setsid nohup ros2 run rqt_image_view rqt_image_view /camera > $L/rqt.log 2>&1 &
[ -z "$NOGUI" ] && setsid nohup nice -n 10 taskset -c 0-3 gz sim -g --render-engine ogre > $L/gz_gui.log 2>&1 &
