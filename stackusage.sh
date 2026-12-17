#!/bin/bash
set -e
export PATH="/e/temp/uhsdr/bin:/usr/bin:/e/build-tools/git/cmd:/e/build-tools/arm-gcc-10/gcc-arm-none-eabi-10.3-2021.10/bin:$PATH"
cd /e/temp/uhsdr/mchf-eclipse
touch drivers/ft8/ft8_rx.c drivers/ft8/decode.c drivers/ft8/ldpc.c drivers/ft8/message.c drivers/ft8/text.c drivers/ft8/ftx_tx.c drivers/ft8/encode.c drivers/ui/ui_handheld.c drivers/audio/audio_driver.c drivers/audio/tx_processor.c
make -j4 CONFIGFLAGS="-DUI_BRD_MCHF -DRF_BRD_MCHF -DEXTERNAL_USE_GFX_CONFIG -DUSE_DISP_320_240 -DUSE_GFX_ILI932x" EXTRACFLAGS="-fno-lto -fstack-usage" drivers/ft8/ft8_rx.o drivers/ft8/decode.o drivers/ft8/ldpc.o drivers/ft8/message.o drivers/ft8/text.o drivers/ft8/ftx_tx.o drivers/ft8/encode.o drivers/ui/ui_handheld.o drivers/audio/audio_driver.o drivers/audio/tx_processor.o
