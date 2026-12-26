#!/bin/bash
# make_sdkconfig.sh <board> <plain|qemu> <output>: derive a configuration from the committed one.
# <board> is a menu entry of main/Kconfig.projbuild, e.g. M5STACK_STICKC_PLUS2_TBV2023.
set -e
sed -E "s/^CONFIG_M5STACK_CORE2=y$/CONFIG_$1=y/; /^# CONFIG_M5STACK_.* is not set$/d" sdkconfig > "$3"
if [ "$2" = qemu ]; then
    sed -i -E "s/^# (CONFIG_ETH_USE_OPENETH) is not set$/\1=y/" "$3"
    # in QIO mode the emulated flash returns wrong data for short reads (SPIFFS does not mount)
    sed -i -E "s/^CONFIG_ESPTOOLPY_FLASHMODE_QIO=y$/CONFIG_ESPTOOLPY_FLASHMODE_DIO=y/; /^# CONFIG_ESPTOOLPY_FLASHMODE_DIO is not set$/d; /^CONFIG_FLASHMODE_QIO=y$/d" "$3"
    echo "CONFIG_ETH_OPENETH_DMA_RX_BUFFER_NUM=8" >> "$3"
    echo "CONFIG_ETH_OPENETH_DMA_TX_BUFFER_NUM=4" >> "$3"
fi
