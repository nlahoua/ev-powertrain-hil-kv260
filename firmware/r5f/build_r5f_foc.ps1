# SPDX-License-Identifier: MIT
# Build Production Cortex-R5F_0 20 kHz FOC TCM Firmware (ode_r5f_foc.elf + ode_r5f_foc_bench.elf)
param(
    [string]$XilinxRoot = "F:\Xilinx\2026.2"
)

$ErrorActionPreference = "Stop"
$R5Dir    = Split-Path -Parent $MyInvocation.MyCommand.Path
$Root     = Join-Path $XilinxRoot "gnu\armr5\nt\gcc-arm-none-eabi"
$ToolBin  = Join-Path $Root "x86_64-w64-mingw32\usr\bin\arm-xilinx-eabi"
$Sysroot  = Join-Path $Root "armv7r-xilinx-eabi"
$BuildDir = Join-Path $R5Dir "build"

$env:PATH = "$ToolBin;$(Join-Path $Root 'x86_64-w64-mingw32\usr\bin');$env:PATH"
New-Item -ItemType Directory -Force $BuildDir | Out-Null

$Gcc  = Join-Path $ToolBin "arm-xilinx-eabi-gcc.exe"
$Size = Join-Path $ToolBin "arm-xilinx-eabi-size.exe"

$CommonFlags = @(
    "-B", "$ToolBin\arm-xilinx-eabi-",
    "--sysroot=$Sysroot",
    "-mcpu=cortex-r5", "-mfpu=vfpv3-d16", "-mfloat-abi=hard",
    "-fno-pie", "-no-pie", "-O3", "-std=c99",
    "-Wall", "-Wextra", "-Werror",
    "-ffreestanding", "-nostdlib", "-nostartfiles",
    "-Wl,--no-warn-rwx-segments", "-Wl,--build-id=none",
    "-T", (Join-Path $R5Dir "r5f_foc_tcm.ld")
)

$Sources = @(
    (Join-Path $R5Dir "r5f_startup.S"),
    (Join-Path $R5Dir "r5f_hw.c"),
    (Join-Path $R5Dir "foc_core.c"),
    (Join-Path $R5Dir "r5f_foc_main.c")
)

Write-Host "=== [1/2] Building Production ode_r5f_foc.elf (Live 20 kHz PL IRQ Mode) ==="
$ProdElf = Join-Path $BuildDir "ode_r5f_foc.elf"
& $Gcc @CommonFlags @Sources -o $ProdElf
if ($LASTEXITCODE -ne 0) { throw "Production R5F FOC build failed ($LASTEXITCODE)" }
& $Size $ProdElf

Write-Host "=== [2/2] Building ode_r5f_foc_bench.elf (TCM Silicon Cycle Benchmark) ==="
$BenchElf = Join-Path $BuildDir "ode_r5f_foc_bench.elf"
& $Gcc @CommonFlags "-DODE_R5F_BENCH_MODE" @Sources -o $BenchElf
if ($LASTEXITCODE -ne 0) { throw "Benchmark R5F FOC build failed ($LASTEXITCODE)" }
& $Size $BenchElf

Write-Host "DONE: R5F TCM ELF images built in $BuildDir"
