#!/bin/bash
# 获取脚本所在目录
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"
XAUTH=/tmp/.docker.xauth
docker run -it \
  --gpus all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e DISPLAY \
  -e QT_X11_NO_MITSHM=1 \
  -e XAUTHORITY=$XAUTH \
  -v "/tmp/.X11-unix:/tmp/.X11-unix" \
  -v "/etc/localtime:/etc/localtime:ro" \
  -v "/dev/input:/dev/input" \
  -v "/run/udev:/run/udev" \
  -v "$SCRIPT_DIR/../third_party/:/root/code/wukong4_perceptive_mpc/third_party/" \
  -v "$SCRIPT_DIR/../.raisim/:/root/.raisim/" \
  --privileged \
  --security-opt seccomp=unconfined \
  --network wukong4_network --ip 192.168.1.120 --mac-address 02:42:c0:a8:01:64 \
  --hostname root-PICO11 \
  --name wukong4-pico \
wukong4:latest
