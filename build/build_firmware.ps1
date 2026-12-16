# build\build_firmware.ps1
# Compile 51 firmware with the Keil command-line toolchain -> build\firmware.hex
# Usage:  powershell -ExecutionPolicy Bypass -File build\build_firmware.ps1
#
# ASCII ONLY -- do not add Chinese comments to this file.
# PowerShell 5.1 reads BOM-less files as ANSI(GBK). UTF-8 Chinese text gets
# mangled, and the trailing byte of some CJK punctuation (the full stop is
# E3 80 82) swallows the newline, so the next code line silently becomes part
# of the comment and never executes. That is exactly how this script broke on
# 2026-12-17: the $srcfile assignment ended up inside a comment.

$ErrorActionPreference = 'Stop'

$c51  = 'D:\keil5\C51\BIN\C51.exe'
$bl51 = 'D:\keil5\C51\BIN\BL51.EXE'
$oh51 = 'D:\keil5\C51\BIN\OH51.EXE'

$root = Split-Path $PSScriptRoot -Parent
$src  = Join-Path $root 'src'
$out  = $PSScriptRoot
$objd = Join-Path $out 'obj'

foreach ($tool in @($c51, $bl51, $oh51)) {
    if (-not (Test-Path $tool)) { Write-Host ("tool not found: " + $tool); exit 1 }
}

New-Item -ItemType Directory -Force $objd | Out-Null
Set-Location $out

# ---- source list (relative to src\) ----
# Add new files here; the script compiles them and collects the OBJs.
$files = @(
    'hal\timer.c',
    'hal\pwm.c',
    'hal\motor.c',
    'main.c'
)

# ---- wipe previous build products so we never link a stale OBJ ----
Remove-Item (Join-Path $objd '*.OBJ') -ErrorAction SilentlyContinue
Remove-Item (Join-Path $objd '*.LST') -ErrorAction SilentlyContinue
Remove-Item (Join-Path $out  'firmware')     -ErrorAction SilentlyContinue
Remove-Item (Join-Path $out  'firmware.M51') -ErrorAction SilentlyContinue
Remove-Item (Join-Path $out  'firmware.hex') -ErrorAction SilentlyContinue

$inc  = "INCDIR($src)"
$objs = @()

foreach ($f in $files) {
    $base    = [System.IO.Path]::GetFileNameWithoutExtension($f)
    $obj     = "obj\$base.OBJ"
    $lst     = "obj\$base.LST"
    $srcfile = '..\src\' + $f

    Write-Host ("=== compile " + $f + " ===") -ForegroundColor Cyan

    # C51 refuses an absolute source path (C318 can't open file), so the source
    # is passed relative to the build dir. OBJECT()/PRINT() redirect the output
    # into obj\; without them the OBJ lands next to the source and pollutes src\.
    & $c51 $srcfile $inc "OBJECT($obj)" "PRINT($lst)"
    if ($LASTEXITCODE -ne 0) {
        Write-Host ("COMPILE FAILED: " + $f) -ForegroundColor Red
        exit 1
    }
    $objs += $obj
}

Write-Host "=== link ===" -ForegroundColor Cyan
# BL51 wants the input list comma-separated; space-separated gives L204.
# BL51 has no HEXFILE control (also L204) -- hex conversion is OH51's job.
#
# Do NOT judge the link by $LASTEXITCODE: BL51 returns non-zero when there are
# warnings even though the link succeeded. L16 "UNCALLED SEGMENT" is expected
# here (some algo functions are not reachable from main). Judge by the output
# file instead, and let a real ERROR show up as a missing M51.
$objlist = $objs -join ','
cmd /c "$bl51 $objlist TO firmware"
if (-not (Test-Path (Join-Path $out 'firmware.M51'))) {
    Write-Host "LINK FAILED" -ForegroundColor Red
    exit 1
}

Write-Host "=== to hex ===" -ForegroundColor Cyan
cmd /c "$oh51 firmware"
if (-not (Test-Path (Join-Path $out 'firmware.hex'))) {
    Write-Host "OH51 FAILED" -ForegroundColor Red
    exit 1
}

$hex = Join-Path $out 'firmware.hex'
if (Test-Path $hex) {
    $sz = (Get-Item $hex).Length
    Write-Host ("OK -> build\firmware.hex  (" + $sz + " bytes)") -ForegroundColor Green
} else {
    Write-Host "hex not produced" -ForegroundColor Red
    exit 1
}

