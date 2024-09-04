# 该工程是 [wukon4_control](http://10.13.21.199:3000/rkzdtc/wukong4_control.git) 的重构版本，包含以下新特征：
1. 源码与ocs2等依赖包解耦，分两个ws编译
2. 提供了两个容器, wukong4-ws 和 wukong4-pico，模拟实物调试过程
3. 不再使用devcontainer作为环境构建工具
4. 容器默认启动了ssh，分配了ip

# 缩写
| 名词     | 含义    |
| -------- | -------- |
| 本地 | 自己计算机 |
| PICO | Wukong上的运控主机，实物调试时代码运行在这里 |
| wukong4-ws | 修改、编译代码的容器 |
| wukong4-pico | 用于模拟实物调试，运行代码的容器，实物调试时不需要 |
| 实物调试 | 在PICO上运行代码 |
| 模拟调试 | 在wukong4-pico上运行代码 |

# Installation
## 本地
克隆仓库
```bash
git clone http://10.13.21.199:3000/rkzdtc/wukong4_perceptive_mpc.git
cd wukong4_perceptive_mpc
```

构建容器
* [docker安装教程](https://mirrors.zju.edu.cn/docs/docker-ce/)
* [NVIDIA Container Toolkit安装教程](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) 该工具用于在docker中使用nvidia显卡

```bash
docker build -f scripts/Dockerfile.ocs2 -t wukong4 scripts/
docker network create --subnet=192.168.1.0/24 wukong4_network
./scripts/start-ws.sh
./scripts/start-pico.sh # Optional
```
以上命令构建了一个镜像wukong4、两个容器：wukong4-ws 和 wukong4-pico
- wukong4 利用docker自动安装所有依赖库，在实物调试时，可参考 Dockerfile.ocs2、workspace-config.sh，在PICO上安装需要的依赖
- wukong4-ws 是主要工作空间，用于修改编译代码，将整个工程目录都挂载进了容器中，
- wukong4-pico 是可选的，目的是尽可能提供和PICO相同的环境，来模拟复制install文件夹到机器人上运行的过程，从而确保CMakeLists.txt中的install规则写的没错
  - 只挂载third_party
  - 自动安装了osqp、qpOASES等库
  - 克隆了RobotModels317，并配置了工作空间
  - ip为192.168.120
- 两个容器基于同一个镜像，区别只在启动脚本start-ws.sh、start-pico.sh

## wukong4-ws
Build ocs2_ws，其中全是不需要修改的ros包，编译出的install文件大约有1G，只需要复制一次即可
```bash
cd /root/code/wukong4_perceptive_mpc
./scripts/ocs2-config.sh
rsync -avzP install/ocs2 root@192.168.1.120:/root/code/wukong4_perceptive_mpc/install/
```
Build perceptive_mpc_ws, 其中是perceptive-mpc的主要代码，包括实物代码、状态估计、nmpc、wbc等，编译出的install不到100M。
实际调试时，修改代码后，将新的install文件夹复制到PICO或wukong4-pico上的对应路径下即可
```bash
./scripts/perceptive-mpc-config.sh
rsync -avzP install/perceptive_mpc root@192.168.1.120:/root/code/wukong4_perceptive_mpc/install/
```

## wukong4-pico (Optional)
raisim Lic.
- 为了将ip设为192.168.1.120，wukong4-pico的网络使用了桥接模式，这也导致主机的raisim lic在该容器内不可用，需要重新申请。
- 不过只要将host-name、ip、MAC地址都固定，每次新建wukong4-pico容器后的raisim lic是一致的，所以不需要重复申请
- 在容器中运行third_party中的linux_raisimCheckMyMachine，得到raisim machine ID，然后去[官网](https://docs.google.com/forms/d/e/1FAIpQLScNL0vbZPDNS93L6Jv6fgR51WTsvXxfhnVOtKDVRdAmHIoG4w/viewform)申请
- 申请到的activation.raisim替换.raisim中的即可

## PICO
PICO的性能太差了，不建议使用docker，所以需要手动安装整个工程的依赖，参考Dockerfile.ocs2、workspace-config.sh手动安装即可
注意：catkin build出的install文件中有大量写死的路径，所以要在本地编译，复制install文件到PICO上运行需要确保二者绝对路径一致，以下是一些需要留意的点
- wukong4_hw需要设置环境变量WORKSPACE, 确保RobotModels317的路径为/root/code/wukong4_perceptive_mpc/third_party, 且/root/.bashrc 中有设置

# RUN 
注意:install中的launch是复制进去的，而devel中的则是链接到源launch文件，所以修改launch文件后需要再build一下否则不会生效

- 本地仿真调试时可以用一个launch文件打开全部节点，且无需设置IP
```bash
cd /root/code/wukong4_perceptive_mpc/
source install/perceptive_mpc/setup.bash
roslaunch wukong4_perceptive perceptive_mpc.launch mrt_type:=local
```

实物调试时，mrt运行在PICO上，其余节点运行在本地，注意：在launch文件中实际已经设置好了ROS_MASTER_URI和ROS_IP，手动export是非必要的
- wukong4-ws
```bash
export ROS_MASTER_URI=http://192.168.1.199:11311/
export ROS_IP=192.168.1.199
cd /root/code/wukong4_perceptive_mpc/
source install/perceptive_mpc/setup.bash
roslaunch wukong4_perceptive perceptive_mpc.launch mrt_type:=remote
```
- PICO / wukong4-pico
```bash
export ROS_MASTER_URI=http://192.168.1.199:11311/
export ROS_IP=192.168.1.120
cd /root/code/wukong4_perceptive_mpc/
source install/perceptive_mpc/setup.bash
roslaunch wukong4_perceptive mrt.launch
```

# Debug
- 正常情况下实物是不能Debug的，除非还没开始控制电机，或者已经掐了急停，这时用apt安装的gdb即可
- launch.json vscode gdb调试配置文件
- gdb-config.sh 安装较新版本的gdb，并配置eigen输出格式使其便于查看

# Q&A
## Q：模拟调试和wukong4-pico的意义：
- A：为了改善实物调试的体验，代码是在本地编译再将install文件复制到PICO进行调试的，但这就涉及到install文件复制到远程后能否执行的问题，模拟调试和wukong4-pico提供了上实物之前的必要检查。

## Q：代码编译好后,在wukong4-ws可以运行，但是在wukong4-pico和PICO无法运行
- A: 检查CMakeLists.txt中的install规则，确保所有的config、launch文件夹复制到share文件夹，include文件复制到include文件夹，.a .so 可执行文件复制到lib文件夹

# Issue
1. wukong4_perceptive_mrt: error while loading shared libraries: libosqp.so: cannot open shared object file: No such file or directory
```bash
sudo ldconfig
```
2. 容器中是root用户，所以在容器中创建的文件都属于root，本地无法修改，如：wukong4_hw是在容器中clone的，本地无法提交修改
```bash
sudo chown -R <user>:<user> wukong4_hw
```
