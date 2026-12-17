#!/bin/bash
# Build the mcHF (STM32F4) firmware of strijar/UHSDR (R1CBU) on Windows,
# with the ARM GNU toolchain installed by winget and MSYS2's make.
set -e
export PATH="/usr/bin:/e/build-tools/git/cmd:/c/Program Files (x86)/Arm GNU Toolchain arm-none-eabi/14.2 rel1/bin:$PATH"
cd /e/temp/uhsdr/mchf-eclipse
arm-none-eabi-gcc --version | head -1
echo "--- make $* ---"
make -j4 "$@"
