@echo off
chcp 65001 >nul
set "PYTHONUTF8=1"
set "PY=C:\Espressif\python_env\idf6.0_py3.13_env\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
set "SCRIPT=%~dp0tab5_push.py"
"%PY%" "%SCRIPT%" --web
if errorlevel 1 (
    echo.
    pause
)
