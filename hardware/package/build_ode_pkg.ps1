# SPDX-License-Identifier: MIT
# Package Ocean Drive E .bit -> .bit.bin via Vitis 2026.2 Bootgen
param(
    [string]$XilinxRoot = "F:\Xilinx\2026.2"
)

$ErrorActionPreference = "Stop"
$PkgDir   = Split-Path -Parent $MyInvocation.MyCommand.Path
$DistDir  = Join-Path $PkgDir "dist_ode"
$Bootgen  = Join-Path $XilinxRoot "Vitis\bin\bootgen.bat"
$BitFile  = Join-Path $PkgDir "..\build\vivado_ode\ocean_drive_e.bit"

if (-not (Test-Path $Bootgen)) { throw "bootgen.bat not found: $Bootgen" }
if (-not (Test-Path $BitFile)) { throw "Bitstream not found: $BitFile" }

New-Item -ItemType Directory -Force $DistDir | Out-Null

Push-Location $PkgDir
try {
    & $Bootgen -arch zynqmp -image ode_bit.bif -process_bitstream bin -w
    if ($LASTEXITCODE -ne 0) { throw "bootgen failed ($LASTEXITCODE)" }
} finally {
    Pop-Location
}

$GenBin = Join-Path $PkgDir "..\build\vivado_ode\ocean_drive_e.bit.bin"
Copy-Item -Force $GenBin (Join-Path $DistDir "ocean-drive-e.bit.bin")
Copy-Item -Force (Join-Path $PkgDir "ocean-drive-e.dtsi") (Join-Path $DistDir "ocean-drive-e.dtsi")
Copy-Item -Force (Join-Path $PkgDir "shell.json") (Join-Path $DistDir "shell.json")
Write-Host "DONE: Ocean Drive E firmware package ready in $DistDir"
