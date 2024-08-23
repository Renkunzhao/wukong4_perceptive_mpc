#!/bin/bash

# 获取脚本所在目录
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" &> /dev/null && pwd)"

# 进入临时目录
cd /tmp

# 下载并解压 ONNX Runtime
wget https://github.com/microsoft/onnxruntime/releases/download/v1.7.0/onnxruntime-linux-x64-1.7.0.tgz
tar xf onnxruntime-linux-x64-1.7.0.tgz

# 创建目标目录结构
sudo mkdir -p /usr/local/include/onnxruntime /usr/local/lib /usr/local/share/cmake/onnxruntime

# 同步文件到系统目录
sudo rsync -a /tmp/onnxruntime-linux-x64-1.7.0/include/ /usr/local/include/onnxruntime
sudo rsync -a /tmp/onnxruntime-linux-x64-1.7.0/lib/ /usr/local/lib
sudo rsync -a $SCRIPT_DIR/../src/ocs2/ocs2_mpcnet/ocs2_mpcnet_core/misc/onnxruntime/cmake/ /usr/local/share/cmake/onnxruntime

# 更新库路径
sudo ldconfig

# 输出成功信息
echo "ONNX Runtime 已成功安装到 /usr/local"