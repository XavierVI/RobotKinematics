#!/bin/bash

mkdir -p build
mkdir -p bin

cd build
cmake ..

cd ..
cmake --build ./build
cmake --install ./build
