# Wukong4 Perceptive MPC
This project is built upon [OCS2](https://github.com/leggedrobotics/ocs2) and [elevation_mapping_cupy](https://github.com/leggedrobotics/elevation_mapping_cupy), enabling the Wukong4 humanoid robot to traverse slopes, stairs, and stepping stones using perceptive Model Predictive Control (MPC).

# Build
## Docker
Docker is used to ensure a reproducible build environment. You need to install [Docker](https://docs.docker.com/engine/install/ubuntu/) and [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html). 
To verify that both are installed correctly, run:
```bash
docker --version
nvidia-smi
docker run --rm --gpus all nvidia/cuda:12.8.0-base-ubuntu22.04 nvidia-smi
```
Then build and start container:
```bash
cd docker
docker compose up -d --build
```

## Build OCS2
```bash
cd /root/code/wukong4_perceptive_mpc
./scripts/install.sh 
cp perceptive_mpc_ws/src/wukong4_perceptive/terrain/* ocs2_ws/src/elevation_mapping_cupy/plane_segmentation/convex_plane_decomposition_ros/data/
./scripts/ocs2-config.sh
# Verify OCS2
source install/ocs2/setup.bash
roslaunch ocs2_legged_robot_ros legged_robot_sqp.launch
```

## Demo
```bash
./scripts/perceptive-mpc-config.sh
source install/perceptive_mpc/setup.bash
# You may need to wait for serval minutes
roslaunch ocs2_anymal_mpc perceptive_mpc_demo.launch 
# You can change terrain in wukong4.launch
roslaunch ocs2_anymal_mpc wukong4.launch 
```

# Debug
- 正常情况下实物是不能Debug的，除非还没开始控制电机，或者已经掐了急停，这时用apt安装的gdb即可
- launch.json vscode gdb调试配置文件
- gdb-config.sh 安装较新版本的gdb，并配置eigen输出格式使其便于查看

# Issue
1. wukong4_perceptive_mrt: error while loading shared libraries: libosqp.so: cannot open shared object file: No such file or directory
```bash
sudo ldconfig
```
2. 容器中是root用户，所以在容器中创建的文件都属于root，本地无法修改，如：wukong4_hw是在容器中clone的，本地无法提交修改
```bash
sudo chown -R <user>:<user> wukong4_hw
```
