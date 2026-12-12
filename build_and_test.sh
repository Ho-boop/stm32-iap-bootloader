#!/usr/bin/env bash
# Linux / macOS 版构建与测试脚本（与 build_and_test.ps1 等价）
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build

COMMON_SRC="shared/crc32.c shared/boot_meta.c shared/iap_protocol.c shared/fw_image.c bootloader/src/boot_fsm.c"
INC="-Ishared -Ibootloader/inc"
FLAGS="-std=c11 -Wall -Wextra -Werror -O2"

echo "[1/4] 编译断电仿真测试套件..."
gcc $FLAGS $INC $COMMON_SRC sim_test/test_powerfail_suite.c -o build/test_powerfail_suite.exe
echo "[2/4] 编译虚拟设备桥接程序..."
gcc $FLAGS $INC $COMMON_SRC sim_test/sim_device_bridge.c -o build/sim_device_bridge.exe
echo "[3/4] 运行断电恢复、校验链路与回滚测试..."
./build/test_powerfail_suite.exe
echo
echo "[4/4] 运行 Python 上位机断点续传联调..."
python3 sim_test/run_demo.py

if command -v arm-none-eabi-gcc >/dev/null 2>&1; then
    echo
    echo "[ARM 构建] arm-none-eabi-gcc 交叉编译 Bootloader，检查是否放得进 16KB..."
    BOOT_SRC="$COMMON_SRC bootloader/src/startup_stm32f103.c bootloader/src/jump.c \
              bootloader/src/spi_flash_w25q64.c bootloader/src/internal_flash_stm32.c \
              bootloader/src/iwdg_stm32.c bootloader/src/uart_ringbuf.c bootloader/src/pvd_stm32.c \
              bootloader/src/boot_main.c"
    arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -std=c11 -Os -ffreestanding -ffunction-sections -fdata-sections \
        -Wall -Wextra -Werror $INC $BOOT_SRC \
        -T linker/stm32f103_boot.ld -nostartfiles --specs=nano.specs -Wl,--gc-sections \
        -Wl,-Map=build/bootloader.map -o build/bootloader.elf
    arm-none-eabi-objcopy -O binary build/bootloader.elf build/bootloader.bin
    arm-none-eabi-size build/bootloader.elf
    echo "  bootloader.bin = $(stat -c %s build/bootloader.bin) / 16384 B"
fi
