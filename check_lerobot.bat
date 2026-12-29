@echo off
setlocal
cd /d "%~dp0"
set "PY=%USERPROFILE%\miniforge3\envs\lerobot\python.exe"
if not exist "%PY%" (
    echo Existing LeRobot environment not found. Activate it and run python check_lerobot.py
    exit /b 1
)
"%PY%" check_lerobot.py %*
exit /b %errorlevel%
