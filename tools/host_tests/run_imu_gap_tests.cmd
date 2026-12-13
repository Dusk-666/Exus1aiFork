@echo off
setlocal
rem ---------------------------------------------------------------------------
rem IMU short-gap compensation (build option IMU_GAP_FILL, runtime default OFF).
rem
rem Kept apart from run_tests.cmd on purpose: the shared runner is not touched
rem by the feature branch.  Run run_tests.cmd for the OFF regression (default
rem build) and this script for the switch itself.
rem
rem   1. imu_gap_trace  : feature omitted vs included but runtime-disabled.
rem                       Both builds must give identical sampling and health traces.
rem   2. test_imu_gap   : ON-only behaviour (prediction, 50 ms boundary,
rem                       trapezoid, long gaps, wraps, beams, stop, resets).
rem ---------------------------------------------------------------------------
cd /d "%~dp0"

set CC=gcc
where %CC% >nul 2>nul
if errorlevel 1 (
  echo [ERROR] no host compiler on PATH. Install MinGW-w64 or edit CC= in this script.
  exit /b 1
)

set INC=-I hostinc -I ..\..\Core\Inc -I ..\..\navigation\lidar_guard
set FLAGS=-std=gnu11 -Wall -Wextra -O1
set SRC=..\..\Core\Src
set OUT=%TEMP%
set FAILED=0

echo === imu_gap_trace: omitted vs runtime-disabled ===
%CC% %FLAGS% %INC% imu_gap_trace.c %SRC%\imu.c %SRC%\pose.c %SRC%\sensor_filter.c ^
  %SRC%\imu_gap.c -o imu_gap_trace_off.exe -lm || goto :fail
%CC% %FLAGS% -DIMU_GAP_FILL=1 %INC% imu_gap_trace.c %SRC%\imu.c %SRC%\pose.c ^
  %SRC%\sensor_filter.c %SRC%\imu_gap.c -o imu_gap_trace_on.exe -lm || goto :fail
imu_gap_trace_off.exe > "%OUT%\imu_gap_trace_off.txt" || set FAILED=1
imu_gap_trace_on.exe > "%OUT%\imu_gap_trace_on.txt" || set FAILED=1
type "%OUT%\imu_gap_trace_off.txt"
fc /b "%OUT%\imu_gap_trace_off.txt" "%OUT%\imu_gap_trace_on.txt" >nul
if errorlevel 1 (
  echo Omitted and runtime-disabled traces DIFFER
  set FAILED=1
) else (
  echo Omitted and runtime-disabled traces identical
)

echo === test_imu_gap (IMU_GAP_FILL=1) ===
%CC% %FLAGS% -DIMU_GAP_FILL=1 %INC% test_imu_gap.c %SRC%\imu.c %SRC%\pose.c ^
  %SRC%\sensor_filter.c %SRC%\imu_gap.c %SRC%\ogm.c -o test_imu_gap.exe -lm || goto :fail
test_imu_gap.exe || set FAILED=1

if "%FAILED%"=="1" (
  echo.
  echo IMU GAP TESTS FAILED
  exit /b 1
)
echo.
echo ALL IMU GAP TESTS PASSED
exit /b 0

:fail
echo.
echo BUILD FAILED
exit /b 1
