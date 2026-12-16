@echo off
rem ECO65 camera calibration - build a folder with ECO65Calibration.exe (PyInstaller, onedir).
rem Run windows\install.bat first. Output: dist\ECO65Calibration\ (copy the whole folder to the target PC).
chcp 65001 >nul
cd /d "%~dp0\.."
".venv\Scripts\python.exe" -m pip install pyinstaller==6.22.3 || (pause & exit /b 1)
".venv\Scripts\python.exe" -m PyInstaller --noconfirm --clean --windowed --name ECO65Calibration ^
  --paths . --add-data "assets;assets" ^
  --collect-all pyorbbecsdk --collect-all pyrealsense2 --collect-all Robotic_Arm ^
  windows\eco65_calibration_entry.py || (pause & exit /b 1)
rem Editable configuration next to the exe (the program uses config\calibration.json beside it).
xcopy /e /i /y config dist\ECO65Calibration\config >nul
echo.
echo [ECO65] dist\ECO65Calibration\ECO65Calibration.exe
pause
