# SPDX-License-Identifier: MIT
# Build Cortex-R5F_0 M0 TCM Bring-Up ELF using Vitis 2026.2 arm-xilinx-eabi-gcc
param(
    [string]$XilinxRoot = "F:\Xilinx\2026.2"
)

$ErrorActionPreference = "Stop"
$BringupDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$Root       = Join-Path $XilinxRoot "gnu\armr5\nt\gcc-arm-none-eabi"
$ToolBin    = Join-Path $Root "x86_64-w64-mingw32\usr\bin\arm-xilinx-eabi"
$Sysroot    = Join-Path $Root "armv7r-xilinx-eabi"
$BuildDir   = Join-Path $BringupDir "build"

$env:PATH = "$ToolBin;$(Join-Path $Root 'x86_64-w64-mingw32\usr\bin');$env:PATH"
New-Item -ItemType Directory -Force $BuildDir | Out-Null

$ElfPath = Join-Path $BuildDir "ode_r5f_heartbeat.elf"
& (Join-Path $ToolBin "arm-xilinx-eabi-gcc.exe") `
    -B "$ToolBin\arm-xilinx-eabi-" `
    "--sysroot=$Sysroot" `
    -mcpu=cortex-r5 -mfpu=vfpv3-d16 -mfloat-abi=hard `
    -fno-pie -no-pie -O2 -Wall -Wextra -Werror `
    -ffreestanding -nostdlib -nostartfiles `
    "-Wl,--no-warn-rwx-segments" "-Wl,--build-id=none" `
    -T (Join-Path $BringupDir "r5f_tcm.ld") `
    (Join-Path $BringupDir "startup.S") `
    (Join-Path $BringupDir "r5f_heartbeat.c") `
    -o $ElfPath

if ($LASTEXITCODE -ne 0) { throw "R5F build failed ($LASTEXITCODE)" }
& (Join-Path $ToolBin "arm-xilinx-eabi-size.exe") $ElfPath
Write-Host "DONE: $ElfPath"
