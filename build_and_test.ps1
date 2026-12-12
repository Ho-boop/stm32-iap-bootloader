$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
Push-Location $Root
try {
    New-Item -ItemType Directory -Force -Path "build" | Out-Null

    $CommonSrc = @(
        "shared/crc32.c",
        "shared/boot_meta.c",
        "shared/iap_protocol.c",
        "shared/fw_image.c",
        "bootloader/src/boot_fsm.c"
    )
    $Includes = @("-Ishared", "-Ibootloader/inc")
    $Flags = @("-std=c11", "-Wall", "-Wextra", "-Werror", "-O2")

    Write-Host "[1/4] 编译断电仿真测试套件..." -ForegroundColor Cyan
    & gcc @Flags @Includes @CommonSrc "sim_test/test_powerfail_suite.c" -o "build/test_powerfail_suite.exe"
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    Write-Host "[2/4] 编译虚拟设备桥接程序..." -ForegroundColor Cyan
    & gcc @Flags @Includes @CommonSrc "sim_test/sim_device_bridge.c" -o "build/sim_device_bridge.exe"
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    Write-Host "[3/4] 运行断电恢复与回滚测试..." -ForegroundColor Green
    & ".\build\test_powerfail_suite.exe"
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    Write-Host "`n[4/4] 运行 Python 上位机断点续传联调..." -ForegroundColor Green
    & python "sim_test/run_demo.py"
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    $ArmBin   = "D:\Program Files\ARM\ARMCLANG\bin"
    $ArmClang = Join-Path $ArmBin "armclang.exe"
    $ArmLink  = Join-Path $ArmBin "armlink.exe"
    $FromElf  = Join-Path $ArmBin "fromelf.exe"
    if (Test-Path $ArmClang) {
        Write-Host "`n[ARM 构建] 编译并链接 STM32F103 Bootloader 镜像..." -ForegroundColor Cyan
        $BootSrc = @(
            "shared/crc32.c",
            "shared/boot_meta.c",
            "shared/iap_protocol.c",
            "shared/fw_image.c",
            "bootloader/src/boot_fsm.c",
            "bootloader/src/startup_stm32f103.c",
            "bootloader/src/jump.c",
            "bootloader/src/spi_flash_w25q64.c",
            "bootloader/src/internal_flash_stm32.c",
            "bootloader/src/iwdg_stm32.c",
            "bootloader/src/uart_ringbuf.c",
            "bootloader/src/pvd_stm32.c",
            "bootloader/src/boot_main.c"
        )
        $BootObjs = @()
        foreach ($f in $BootSrc) {
            $obj = "build/" + ([System.IO.Path]::GetFileNameWithoutExtension($f)) + ".o"
            $BootObjs += $obj
            & $ArmClang --target=arm-arm-none-eabi -mcpu=cortex-m3 -mthumb -std=c11 -O1 -ffreestanding -Wall -Wextra -Werror @Includes -c $f -o $obj
            if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        }
        & $ArmClang --target=arm-arm-none-eabi -mcpu=cortex-m3 -mthumb -std=c11 -O1 -ffreestanding -Wall -Wextra -Werror @Includes -c "app/src/app_main.c" -o "build/app_main.o"
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

        if ((Test-Path $ArmLink) -and (Test-Path $FromElf)) {
            & $ArmLink --cpu=Cortex-M3 --scatter="linker/stm32f103_boot.sct" --entry=Reset_Handler --info=totals @BootObjs -o "build/bootloader.axf"
            if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
            & $FromElf --bin --output="build/bootloader.bin" "build/bootloader.axf"
            if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

            $binBytes = [System.IO.File]::ReadAllBytes((Join-Path $Root "build\bootloader.bin"))
            $msp   = [BitConverter]::ToUInt32($binBytes, 0)
            $reset = [BitConverter]::ToUInt32($binBytes, 4)
            Write-Host ("  PASS: 生成 build/bootloader.bin ({0} / 16384 字节)" -f $binBytes.Length) -ForegroundColor Green
            Write-Host ("        向量表校验: MSP=0x{0:X8}, Reset_Handler=0x{1:X8} (Thumb={2})" -f $msp, $reset, (($reset -band 1) -eq 1)) -ForegroundColor Green
        }
    }
} finally {
    Pop-Location
}
