# SPDX-License-Identifier: MIT
param(
    [string]$XilinxRoot = "F:\Xilinx\2026.2"
)

$ErrorActionPreference = "Stop"
$PkgDir   = Split-Path -Parent $MyInvocation.MyCommand.Path
$DistDir  = Join-Path $PkgDir "dist"
$Bootgen  = Join-Path $XilinxRoot "Vivado\bin\bootgen.bat"
$BitFile  = [System.IO.Path]::GetFullPath((Join-Path $PkgDir "..\build\vivado\ocean_drive_filters.bit"))

New-Item -ItemType Directory -Force $DistDir | Out-Null
Copy-Item -Force (Join-Path $PkgDir "shell.json") (Join-Path $DistDir "shell.json")
Copy-Item -Force (Join-Path $PkgDir "ocean-drive-filters.dtsi") (Join-Path $DistDir "ocean-drive-filters.dtsi")

if (Test-Path $BitFile) {
    if (-not (Test-Path $Bootgen)) { throw "bootgen.bat not found: $Bootgen" }
    Push-Location $PkgDir
    try {
        & $Bootgen -arch zynqmp -image bit.bif -process_bitstream bin -w
        if ($LASTEXITCODE -ne 0) { throw "bootgen failed with exit code $LASTEXITCODE" }
    } finally {
        Pop-Location
    }

    $GenBin1 = Join-Path (Split-Path $BitFile -Parent) "ocean_drive_filters.bit.bin"
    $GenBin2 = Join-Path $PkgDir "ocean_drive_filters.bit.bin"
    $TargetBin = Join-Path $DistDir "ocean-drive-filters.bit.bin"
    if (Test-Path $GenBin1) {
        Move-Item -Force $GenBin1 $TargetBin
    } elseif (Test-Path $GenBin2) {
        Move-Item -Force $GenBin2 $TargetBin
    } else {
        throw "bootgen did not emit ocean_drive_filters.bit.bin"
    }
    Write-Host "Generated $TargetBin"
} else {
    Write-Warning "Bitstream not present yet ($BitFile) - skipped .bit.bin generation."
}
