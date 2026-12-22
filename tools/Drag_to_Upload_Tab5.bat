@echo off
chcp 65001 >nul
set "PYTHONUTF8=1"
set "PY=C:\Espressif\python_env\idf6.0_py3.13_env\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
set "SCRIPT=%~dp0tab5_push.py"

if "%~1"=="" (
    echo Drag and drop a .bin file or ESP-IDF build folder onto this icon!
    echo.
    "%PY%" "%SCRIPT%" --list
    pause
    exit /b 0
)

"%PY%" "%SCRIPT%" %*
echo.
pause
