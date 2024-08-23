#!/bin/bash

# 获取项目根目录
PROJECT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"/../
cd $PROJECT_DIR/perceptive_mpc_ws/src

# Clone wukong4_hw
git clone --recurse-submodules -b WukongIV-03 http://10.13.21.199:3000/Lab317-Humanoid/wukong4_hw.git

cd $PROJECT_DIR/perceptive_mpc_ws/
catkin init
catkin config --extend $PROJECT_DIR/install/ocs2/
catkin config --install
catkin config --install-space $PROJECT_DIR/install/perceptive_mpc/
catkin config -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DSIMULATION=ON --cmake-args -Wno-dev
catkin build

cd $PROJECT_DIR
rsync -avzP install/perceptive_mpc root@192.168.1.120:/root/code/wukong4_perceptive_mpc/install/