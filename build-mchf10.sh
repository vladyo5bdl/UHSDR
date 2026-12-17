#!/bin/bash
set -e
export PATH="/e/temp/uhsdr/bin:/usr/bin:/e/build-tools/git/cmd:/e/build-tools/arm-gcc-10/gcc-arm-none-eabi-10.3-2021.10/bin:$PATH"
cd /e/temp/uhsdr/mchf-eclipse
arm-none-eabi-gcc --version | head -1
python3 --version
echo "--- make $* ---"
make -j4 "$@"