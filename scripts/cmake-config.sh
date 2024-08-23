#!/bin/bash

cd $WORKSPACE
git clone --depth=1 https://gitlab.kitware.com/cmake/cmake.git
cd cmake
mkdir build
cd build
cmake ..
make -j$(nproc) && sudo make install