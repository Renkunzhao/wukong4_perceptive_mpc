#!/bin/bash

echo "Config gdb-14.2 debugger..."

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"
DEBUG_DIR="$SCRIPT_DIR"/../debug
cd $DEBUG_DIR

# 修改ptrace_scope以允许非root用户调试
sudo sh -c 'echo 0 > /proc/sys/kernel/yama/ptrace_scope'

# 卸载原来的gdb
sudo apt -y purge gdb

# 安装gdb 14.2
if [[ -d "gdb-14.2" ]]; then
    echo "gdb-14.2 exists."
else
    echo "Downloading gdb-14.2..."
    wget http://ftp.gnu.org/gnu/gdb/gdb-14.2.tar.xz
    tar xf gdb-14.2.tar.xz
    cd gdb-14.2
    ./configure --prefix=/usr/local --with-python=/usr/bin/python3
    make -j18
fi
cd $DEBUG_DIR/gdb-14.2
sudo make install
echo 'export PATH=/usr/local/bin/gdb:$PATH' >> ~/.bashrc
source ~/.bashrc
gdb -v

# 设置.gdbinit 加载eigen gdb printers
EIGEN_PRINTERS_PATH="$SCRIPT_DIR/../debug"
# 读取模板文件并替换占位符为实际路径，然后写入.gdbinit文件
sed "s|EIGEN_PRINTERS_PATH|$EIGEN_PRINTERS_PATH|g" $EIGEN_PRINTERS_PATH/.gdbinit > $HOME/.gdbinit
echo "Updated .gdbinit at $HOME/.gdbinit with Eigen printers path."