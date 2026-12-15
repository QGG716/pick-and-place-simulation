@echo off
rem ECO65 camera calibration - create .venv and install dependencies (Windows 10/11 x64).
rem Needs Python 3.10 x64 from python.org (with tcl/tk, "py" launcher). Internet access for pip.
chcp 65001 >nul
cd /d "%~dp0\.."
set PYLAUNCH=py -3.10
%PYLAUNCH% -c "import sys" 2>nul || set PYLAUNCH=python
%PYLAUNCH% -c "import sys,tkinter; assert sys.version_info[:2]>=(3,10); print(sys.version)" || (
  echo [ECO65] Python 3.10 x64 with tkinter not found. 请先安装 Python 3.10 x64（python.org，勾选 tcl/tk 和 py launcher）
  pause & exit /b 1
)
if not exist ".venv\Scripts\python.exe" %PYLAUNCH% -m venv .venv || (pause & exit /b 1)
".venv\Scripts\python.exe" -m pip install --upgrade pip
".venv\Scripts\python.exe" -m pip install -r requirements-windows.txt || (pause & exit /b 1)
".venv\Scripts\python.exe" -m pytest -q tests
echo.
echo [ECO65] Done. Start with run.bat.  安装完成，双击 run.bat 启动。
pause
