@echo off
setlocal
cd /d "%~dp0" || exit /b 1
set "PORT=COM6"
if not "%~1"=="" set "PORT=%~1"

py -3 -c "import serial, numpy, PIL" >nul 2>nul
if errorlevel 1 (
  echo Install Python 3 and its dashboard dependencies:
  echo   py -3 -m pip install pyserial numpy pillow
  pause
  exit /b 1
)

py -3 web_dash.py --port "%PORT%" --no-debug
set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" pause
exit /b %RC%
