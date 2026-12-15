@echo off
rem ECO65 camera calibration - start (Windows). Extra arguments are passed on, e.g. --config other.json
chcp 65001 >nul
cd /d "%~dp0"
if exist ".venv\Scripts\python.exe" (
  ".venv\Scripts\python.exe" -m eco65_calib %*
) else (
  echo [ECO65] .venv not found - run windows\install.bat first.  未找到 .venv，请先运行 windows\install.bat
  pause
  exit /b 1
)
if errorlevel 1 pause
