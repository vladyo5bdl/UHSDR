#!/bin/bash
set -e
export PATH="/e/temp/uhsdr/bin:/usr/bin:/e/build-tools/git/cmd:/e/build-tools/arm-gcc-10/gcc-arm-none-eabi-10.3-2021.10/bin:$PATH"
export CONFIGFLAGS="-DUI_BRD_MCHF -DRF_BRD_MCHF -DEXTERNAL_USE_GFX_CONFIG -DUSE_DISP_320_240 -DUSE_GFX_ILI932x"
cd /e/temp/uhsdr/mchf-eclipse
arm-none-eabi-gcc --version | head -1
echo "--- make $* ---"
make -j4 "$@"