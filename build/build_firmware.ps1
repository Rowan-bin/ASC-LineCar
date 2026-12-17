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
    'algo\line_sensor.c',
    'algo\pid.c',
    'algo\motor_mix.c',
    'algo\odometer.c',
    'algo\car_fsm.c',
    'hal\timer.c',
    'hal\pwm_calc.c',
    'hal\pwm.c',
    'hal\key_calc.c',
    'hal\motor.c',
    'hal\gpio.c',
    'main.c'
)

# ---- wipe previous build products so we never link a stale OBJ ----
Remove-Item (Join-Path $objd '*.OBJ') -ErrorAction SilentlyContinue
Remove-Item (Join-Path $objd '*.LST') -ErrorAction SilentlyContinue
Remove-Item (Join-Path $out  'firmware')     -ErrorAction SilentlyContinue
Remove-Item (Join-Path $out  'firmware.M51') -ErrorAction SilentlyContinue
Remove-Item (Join-Path $out  'firmware.hex') -ErrorAction SilentlyContinue

# INCDIR must cover both src\ (config.h) and src\algo\ (line_sensor.h, car_fsm.h).
# car_fsm.c used to find line_sensor.h because they sit in the same directory,
# so this only broke once hal\gpio.c started including it.
$inc  = "INCDIR($src;$src\algo)"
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
    #
    # ⚠️ C51 returns a NON-ZERO exit code when there are warnings, so do not
    # judge by $LASTEXITCODE -- only "*** ERROR" means the compile really
    # failed. (Same trap as BL51's L1/L2 below.) Warnings are printed instead,
    # so they actually get read.
    $ErrorActionPreference = 'Continue'
    $ccLog = & $c51 $srcfile $inc "OBJECT($obj)" "PRINT($lst)" 2>&1 | Out-String
    $ErrorActionPreference = 'Stop'

    if ($ccLog -match '\*\*\* ERROR') {
        Write-Host $ccLog
        Write-Host ("COMPILE FAILED: " + $f) -ForegroundColor Red
        exit 1
    }

    $ccLog -split "`r?`n" | Where-Object { $_ -match 'WARNING' } | ForEach-Object {
        Write-Host ("  " + $_.Trim())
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

# Capture BL51 output so we can inspect it. ErrorActionPreference has to be
# Continue while doing this: with 'Stop', the native command's stderr (which
# is where BL51 writes its warnings) is turned into a terminating error.
$ErrorActionPreference = 'Continue'
$linkLog = cmd /c "$bl51 $objlist TO firmware" 2>&1 | Out-String
$ErrorActionPreference = 'Stop'

if (-not (Test-Path (Join-Path $out 'firmware.M51'))) {
    Write-Host $linkLog
    Write-Host "LINK FAILED" -ForegroundColor Red
    exit 1
}

# L1/L2 (unresolved external symbol) are FATAL even though BL51 still emits an
# M51 and OH51 still produces a hex: the call sites resolve to nothing, so the
# firmware burns and runs but the feature silently does nothing.
#
# 2026-12-17: pwm_calc.c and key_calc.c were missing from the file list after
# pwm.c/gpio.c were switched to call them. The build reported 0 ERROR, produced
# a hex, and the code size even dropped 89 bytes -- only reading the warnings
# revealed it. That is why this check exists.
#
# L16 (UNCALLED SEGMENT) is NOT fatal: it just means a function is linked but
# never called, which is expected while the firmware is being assembled.
if ($linkLog -match 'UNRESOLVED EXTERNAL') {
    Write-Host $linkLog
    Write-Host "LINK FAILED: unresolved external symbols (see log above)" -ForegroundColor Red
    exit 1
}

# Always surface the link summary (Program Size, warning list). Swallowing it is
# how the missing pwm_calc.c/key_calc.c went unnoticed for one build.
$linkLog -split "`r?`n" | Where-Object { $_ -match 'Program Size|WARNING|ERROR' } | ForEach-Object {
    Write-Host $_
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

