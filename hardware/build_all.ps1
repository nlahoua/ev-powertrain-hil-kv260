# SPDX-License-Identifier: MIT
# One-click Host Build for KV260 4-Filter Overlay (Vitis HLS + Vivado + Bootgen)
# Requires a valid Vivado/Vitis license (or Vivado ML Standard Edition) on the host.
param(
    [string]$XilinxRoot = "F:\Xilinx\2026.2"
)

$ErrorActionPreference = "Stop"
$OverlayDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$VitisRun   = Join-Path $XilinxRoot "Vitis\bin\vitis-run.bat"
$VivadoBat  = Join-Path $XilinxRoot "Vivado\bin\vivado.bat"
$IpZip      = Join-Path $OverlayDir "build\ip\ocean_drive_filters_ip.zip"
$IpRepo     = Join-Path $OverlayDir "build\ip\repo\ocean_drive_filters"
$VivBuild   = Join-Path $OverlayDir "build\vivado"

if (-not (Test-Path $VitisRun)) { throw "vitis-run.bat not found: $VitisRun" }
if (-not (Test-Path $VivadoBat)) { throw "vivado.bat not found: $VivadoBat" }

Write-Host "=== [1/4] Vitis HLS C-Sim + Synthesis + IP Export ==="
Push-Location (Join-Path $OverlayDir "hls")
try {
    & $VitisRun --mode hls --tcl run_hls.tcl
    if ($LASTEXITCODE -ne 0) { throw "Vitis HLS failed with exit code $LASTEXITCODE" }
} finally {
    Pop-Location
}

Write-Host "=== [2/4] Unpacking HLS IP Catalog Archive ==="
if (Test-Path $IpRepo) { Remove-Item -Recurse -Force $IpRepo }
New-Item -ItemType Directory -Force $IpRepo | Out-Null
Expand-Archive -Path $IpZip -DestinationPath $IpRepo -Force

Write-Host "=== [3/4] Vivado Block Design, Implementation & Bitstream ==="
New-Item -ItemType Directory -Force $VivBuild | Out-Null
Push-Location (Join-Path $OverlayDir "vivado")
try {
    & $VivadoBat -mode batch -nojournal -log (Join-Path $VivBuild "vivado.log") -source build_overlay.tcl
    if ($LASTEXITCODE -ne 0) { throw "Vivado build failed with exit code $LASTEXITCODE" }
} finally {
    Pop-Location
}

Write-Host "=== [4/4] Packaging .bit.bin via Bootgen ==="
& (Join-Path $OverlayDir "package\build_ubuntu_pkg.ps1") -XilinxRoot $XilinxRoot
if ($LASTEXITCODE -ne 0) { throw "Packaging failed with exit code $LASTEXITCODE" }

Write-Host "DONE: Bitstream, XSA, and .bit.bin ready in $OverlayDir\package\dist"
