# 获取项目根目录
PROJECT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"/../
mkdir -p $PROJECT_DIR/lib

############################################
# 安装 cmake (osqp 依赖)
cd $WORKSPACE/lib
git clone --depth=1 https://gitlab.kitware.com/cmake/cmake.git
cd cmake
mkdir build
cd build
cmake ..
make -j$(nproc) && sudo make install

############################################
# 安装 osqp
cd $WORKSPACE/lib
echo "Executing actions for osqp..."
echo "Downloading osqp..."
git clone https://github.com/osqp/osqp.git
cd osqp
git checkout c7de4a6748e31be0b91a2cac2eb51625c89ca380
mkdir build
cd build
bash -c "cmake -DOSQP_USE_LONG=OFF -DCMAKE_POLICY_VERSION_MINIMUM=3.5 .."
make -j$(nproc) && sudo make install

############################################
# 安装 qpOASES
cd $WORKSPACE/lib
echo "Executing actions for qpOASES..."
echo "Downloading qpOASES..."
git clone --recurse-submodules --depth=1 https://github.com/coin-or/qpOASES.git
cd qpOASES
mkdir build
cd build
bash -c "cmake -DCMAKE_POSITION_INDEPENDENT_CODE=TRUE .."         # set -fPIC option; otherwise qpOASES can't be linked by shared lib
make -j$(nproc) && sudo make install