# test\run_tests.ps1 -- compile + run all PC-side algo tests
# Usage:  powershell -ExecutionPolicy Bypass -File test\run_tests.ps1
# ASCII only (avoid codepage issues on this machine).

$ErrorActionPreference = 'Stop'

$gcc  = 'D:\Program Files (x86)\Dev-Cpp\MinGW64\bin\gcc.exe'
$root = Split-Path $PSScriptRoot -Parent
$src  = Join-Path $root 'src'
$algo = Join-Path $src  'algo'
$hal  = Join-Path $src  'hal'
$out  = Join-Path $root 'test\build'

if (-not (Test-Path $gcc)) { Write-Host "gcc not found: $gcc"; exit 1 }
New-Item -ItemType Directory -Force $out | Out-Null

# name -> source files (relative to repo root)
$tests = @(
    @{ name = 'test_line_sensor'; files = @('test\test_line_sensor.c', 'src\algo\line_sensor.c') },
    @{ name = 'test_pid';         files = @('test\test_pid.c',         'src\algo\pid.c') },
    @{ name = 'test_motor_mix';   files = @('test\test_motor_mix.c',   'src\algo\motor_mix.c') },
    @{ name = 'test_odometer';    files = @('test\test_odometer.c',    'src\algo\odometer.c') },
    @{ name = 'test_car_fsm';     files = @('test\test_car_fsm.c',     'src\algo\car_fsm.c', 'src\algo\line_sensor.c', 'src\algo\pid.c', 'src\algo\motor_mix.c', 'src\algo\odometer.c') },
    @{ name = 'sim_lap';          files = @('test\sim\sim_lap.c',     'src\algo\car_fsm.c', 'src\algo\line_sensor.c', 'src\algo\pid.c', 'src\algo\motor_mix.c', 'src\algo\odometer.c', 'test\sim\track.c', 'test\sim\vehicle.c') },
    # Pure-logic helpers pulled out of hal/ so they can be tested on PC.
    # These cover two bugs found on 2026-12-17: PWM duty conversion (50% turning
    # into 100% when the period is not 100) and the power-on false start.
    @{ name = 'test_pwm_calc';    files = @('test\test_pwm_calc.c',    'src\hal\pwm_calc.c') },
    @{ name = 'test_key_calc';    files = @('test\test_key_calc.c',    'src\hal\key_calc.c') }
)

$failed = 0
foreach ($t in $tests) {
    $exe = Join-Path $out ($t.name + '.exe')
    $args = @('-O1', '-std=gnu89', '-Wall', '-Wextra', '-I', $src, '-I', $algo, '-I', $hal, '-o', $exe)
    foreach ($f in $t.files) { $args += (Join-Path $root $f) }

    Write-Host ("=== compile " + $t.name + " ===") -ForegroundColor Cyan
    & $gcc @args
    if ($LASTEXITCODE -ne 0) { Write-Host "COMPILE FAILED" -ForegroundColor Red; $failed++; continue }

    Write-Host ("=== run " + $t.name + " ===") -ForegroundColor Cyan
    & $exe
    if ($LASTEXITCODE -ne 0) { Write-Host "TEST FAILED" -ForegroundColor Red; $failed++ }
}

if ($failed -gt 0) { Write-Host ("$failed test(s) failed") -ForegroundColor Red; exit 1 }
Write-Host "ALL TESTS PASSED" -ForegroundColor Green
exit 0
